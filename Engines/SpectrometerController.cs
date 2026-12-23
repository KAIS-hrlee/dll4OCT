using System;
using System.Collections.Generic;
using System.IO;
using System.Threading;

namespace OctEngine_Ascan.Hardware
{
    /// <summary>
    /// Wasatch CS800-840 (Teledyne e2v OctoPlus USB 3.0) 분광기 GenTL 제어기
    /// </summary>
    public class SpectrometerController : IDisposable
    {
        private int _pixelCount = 2048;
        private double _exposureUs = 3.33;
        private int _lineRateHz = 50000;
        private int _linesPerBuffer = 1;

        private bool _isOpen = false;
        private volatile bool _isAcquiring = false;
        private bool _useHardwareTrigger = false;

        // GenTL 네이티브 핸들 계층
        private static int _genTlLibRefCount = 0;
        private static readonly object _libInitLock = new object();
        private bool _holdsLibRef = false;

        private IntPtr _tlHandle = IntPtr.Zero;
        private IntPtr _ifHandle = IntPtr.Zero;
        private IntPtr _deviceHandle = IntPtr.Zero;
        private IntPtr _remotePortHandle = IntPtr.Zero;
        private IntPtr _dsHandle = IntPtr.Zero;
        private IntPtr _newBufferEventHandle = IntPtr.Zero;

        private GenICamPortMap _nodeMap;

        // default.json 실전 스펙 기준: 네이티브 DMA 버퍼 16개, 이벤트 타임아웃 400ms
        private const int NativeDmaBufferCount = 16;
        private const ulong NativeEventTimeoutMs = 400;
        private readonly List<IntPtr> _nativeBuffers = new List<IntPtr>(NativeDmaBufferCount);
        private ulong _allocatedPayloadBytes = 0;

        private Thread _acqThread;
        private CancellationTokenSource _acqCts;

        // 카메라 버퍼 Height가 _linesPerBuffer보다 작을 때(예: 1라인 전송) 프레임을 조립하는 무할당 스테이징 버퍼
        private ushort[] _lineAccumulator;
        private int _accumulatedLines = 0;

        // 상위 DSP 전달용 64-슬롯 링 버퍼 (GC 병목 및 트리거 누락 방지)
        private const int RingCapacity = 64;
        private ushort[][] _ringBuffer;
        private int _writeIndex = 0;
        private int _readIndex = 0;
        private SemaphoreSlim _frameReadySignal;
        private readonly object _ringLock = new object();

        // 시뮬레이션 모드 고속화를 위한 사전 생성 간섭 파형 뱅크 (6억 회 Cos 연산 병목 제거)
        private const int SimVariationCount = 64;
        private ushort[][] _simFringeBank;
        private int _simCursor = 0;

        /// <summary>실물 연결 시 false, 장비 입고 전 가상 테스트 시 true</summary>
        public bool SimulationMode { get; set; } = true;

        /// <summary>외부 트리거 입력 소스 노드값 (OctoPlus 기본값 우선 탐색: Line0 / External / Line1)</summary>
        public string ExternalTriggerSource { get; set; } = "Line0";

        public bool IsOpen => _isOpen;
        public double ExposureUs => _exposureUs;

        public bool Initialize(int pixelCount, double exposureUs, int lineRateHz)
        {
            Dispose();

            _pixelCount = Math.Max(256, pixelCount);
            _lineRateHz = Math.Max(1000, lineRateHz);

            // 센서 Readout 여유 시간(약 2.0us) 및 OctoPlus 최소 노출(1.32us) 클램핑
            double linePeriodUs = 1_000_000.0 / _lineRateHz;
            double maxSafeExposureUs = Math.Max(1.32, linePeriodUs - 2.0);
            if (exposureUs > maxSafeExposureUs)
            {
                Console.WriteLine($"[Spectrometer] Exposure({exposureUs:F2}us)가 LinePeriod({linePeriodUs:F2}us) 대비 커서 {maxSafeExposureUs:F2}us로 자동 조정합니다.");
                exposureUs = maxSafeExposureUs;
            }
            _exposureUs = Math.Max(1.32, exposureUs);

            if (SimulationMode)
            {
                BuildSimulatedFringeBank(_pixelCount);
                _isOpen = true;
                Console.WriteLine($"[Spectrometer] Simulation Mode Open (Pixels: {_pixelCount}, Exp: {_exposureUs:F2}us, Rate: {_lineRateHz}Hz)");
                return true;
            }

            if (IntPtr.Size != 8)
            {
                Console.WriteLine("[Spectrometer] CamCmosOctUsb3.dll은 64-bit(x64) 전용입니다.");
                return false;
            }

            try
            {
                EnsureGenTlLibraryInitialized();

                // 1. Transport Layer 오픈 및 인터페이스 검색
                CheckGenTl(GenTlNative.TLOpen(out _tlHandle), "TLOpen");
                GenTlNative.TLUpdateInterfaceList(_tlHandle, out _, 1000);
                CheckGenTl(GenTlNative.TLGetNumInterfaces(_tlHandle, out uint numIfaces), "TLGetNumInterfaces");

                if (numIfaces == 0)
                    throw new InvalidOperationException("GenTL USB3 인터페이스가 감지되지 않았습니다.");

                for (uint i = 0; i < numIfaces && _deviceHandle == IntPtr.Zero; i++)
                {
                    string ifId = QueryIndexedId((uint idx, byte[] buf, ref ulong sz) => GenTlNative.TLGetInterfaceID(_tlHandle, idx, buf, ref sz), i);
                    if (string.IsNullOrEmpty(ifId)) continue;

                    if (GenTlNative.TLOpenInterface(_tlHandle, ifId, out IntPtr hIf) != GenTlNative.GC_ERR_SUCCESS)
                        continue;

                    GenTlNative.IFUpdateDeviceList(hIf, out _, 1000);
                    if (GenTlNative.IFGetNumDevices(hIf, out uint numDevs) == GenTlNative.GC_ERR_SUCCESS && numDevs > 0)
                    {
                        string devId = QueryIndexedId((uint idx, byte[] buf, ref ulong sz) => GenTlNative.IFGetDeviceID(hIf, idx, buf, ref sz), 0);
                        int openErr = GenTlNative.IFOpenDevice(hIf, devId, GenTlNative.DEVICE_ACCESS_CONTROL, out _deviceHandle);
                        if (openErr != GenTlNative.GC_ERR_SUCCESS)
                        {
                            openErr = GenTlNative.IFOpenDevice(hIf, devId, GenTlNative.DEVICE_ACCESS_EXCLUSIVE, out _deviceHandle);
                        }

                        if (openErr == GenTlNative.GC_ERR_SUCCESS && _deviceHandle != IntPtr.Zero)
                        {
                            _ifHandle = hIf;
                            Console.WriteLine($"[Spectrometer] OctoPlus USB3 Device Connected: {devId} (Interface: {ifId})");
                            break;
                        }
                    }

                    GenTlNative.IFClose(hIf);
                }

                if (_deviceHandle == IntPtr.Zero)
                    throw new InvalidOperationException("연결된 OctoPlus USB3 분광기를 찾을 수 없습니다. (전원 및 USB3 케이블 확인)");

                // 2. 원격 디바이스 포트 오픈 및 내장 GenICam XML 레지스터 맵 로드
                CheckGenTl(GenTlNative.DevGetPort(_deviceHandle, out _remotePortHandle), "DevGetPort");
                string xmlDumpPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "OctoPlus_GenICam.xml");
                _nodeMap = GenICamPortMap.LoadFromRemotePort(_remotePortHandle, xmlDumpPath);
                Console.WriteLine($"[Spectrometer] GenICam XML Loaded: {_nodeMap.IsXmlLoaded}");

                // 3. 센서 포맷(2048px, 12-bit -> 16-bit ushort), Line Rate, Exposure 설정
                ConfigureSensorParameters();
                SetExternalTriggerMode(_useHardwareTrigger);

                // 4. DataStream 오픈 및 NewBuffer 이벤트 등록
                CheckGenTl(GenTlNative.DevGetNumDataStreams(_deviceHandle, out uint numStreams), "DevGetNumDataStreams");
                if (numStreams == 0)
                    throw new InvalidOperationException("분광기 DataStream이 존재하지 않습니다.");

                string dsId = QueryIndexedId((uint idx, byte[] buf, ref ulong sz) => GenTlNative.DevGetDataStreamID(_deviceHandle, idx, buf, ref sz), 0);
                CheckGenTl(GenTlNative.DevOpenDataStream(_deviceHandle, dsId, out _dsHandle), "DevOpenDataStream");
                CheckGenTl(GenTlNative.GCRegisterEvent(_dsHandle, GenTlNative.EVENT_NEW_BUFFER, out _newBufferEventHandle), "GCRegisterEvent(EVENT_NEW_BUFFER)");

                _isOpen = true;
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Spectrometer] GenTL Initialize Failed: {ex.Message}");
                LastError = ex.Message;
                Log($"[Spectrometer] GenTL Initialize Failed: {ex.Message}");
                Dispose();
                return false;
            }
        }
        public string LastError { get; private set; } = string.Empty;
        public event Action<string> LogGenerated;

        private void Log(string msg)
        {
            Console.WriteLine(msg);
            System.Diagnostics.Trace.WriteLine(msg);
            LogGenerated?.Invoke(msg);
        }
        /// <summary>
        /// 트리거 모드 전환 (1D 정렬 프리뷰: Free-Run(false), 2D/3D 스캔: NI-DAQ PFI4 External Trigger(true))
        /// </summary>
        public void SetExternalTriggerMode(bool enableHardwareTrigger)
        {
            _useHardwareTrigger = enableHardwareTrigger;
            if (SimulationMode || _nodeMap == null || !_nodeMap.IsXmlLoaded) return;

            bool wasAcquiring = _isAcquiring;
            if (wasAcquiring) StopAcquisition();

            try
            {
                // 프레임 트리거가 켜져 있으면 끄고 라인 트리거(LineStart) 기준으로 제어
                if (_nodeMap.TrySetEnum("TriggerSelector", "FrameStart", "AcquisitionStart"))
                {
                    _nodeMap.TrySetEnum("TriggerMode", "Off", "Disable");
                }

                _nodeMap.TrySetEnum("TriggerSelector", "LineStart", "LineTrigger");

                if (enableHardwareTrigger)
                {
                    _nodeMap.TrySetEnum("TriggerSource", ExternalTriggerSource, "Line0", "External", "ExtTrig", "Line1");
                    _nodeMap.TrySetEnum("TriggerActivation", "RisingEdge", "Rising");
                    bool ok = _nodeMap.TrySetEnum("TriggerMode", "On", "Enable", "External") ||
                              _nodeMap.TrySetEnum("TriggerPreset", "Triggered", "External");
                    Console.WriteLine($"[Spectrometer] External Line Trigger Enabled (RisingEdge, Applied:{ok})");
                }
                else
                {
                    bool ok = _nodeMap.TrySetEnum("TriggerMode", "Off", "Disable", "FreeRun") ||
                              _nodeMap.TrySetEnum("TriggerPreset", "FreeRun", "Internal");
                    Console.WriteLine($"[Spectrometer] Internal Free-Run Trigger Enabled (Applied:{ok})");
                }
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Spectrometer] SetExternalTriggerMode Warning: {ex.Message}");
            }
        }

        /// <summary>
        /// 수집 버퍼 할당 및 스트리밍 대기(Arming) 시작
        /// </summary>
        /// <param name="linesPerFrame">한 번에 묶어 올릴 라인 수 (1D=1, 3D=xLines+flybackSamples)</param>
        /// <param name="expectedFrames">예상 총 프레임 수 (0이면 연속 스트리밍)</param>
        public void StartAcquisition(int linesPerFrame = 1, int expectedFrames = 0)
        {
            if (!_isOpen) return;
            StopAcquisition();

            _linesPerBuffer = Math.Max(1, linesPerFrame);
            int samplesPerFrame = _linesPerBuffer * _pixelCount;
            AllocateRingBuffer(samplesPerFrame);

            if (_lineAccumulator == null || _lineAccumulator.Length != samplesPerFrame)
                _lineAccumulator = new ushort[samplesPerFrame];
            _accumulatedLines = 0;

            if (SimulationMode)
            {
                _isAcquiring = true;
                return;
            }

            try
            {
                // 1. 카메라 버퍼 높이(Height = linesPerFrame) 반영 시도 후 실제 PayloadSize 조회
                _nodeMap?.TrySetInteger("TLParamsLocked", 0);
                _nodeMap?.TrySetInteger("Height", _linesPerBuffer);
                _nodeMap?.TrySetInteger("BufferHeight", _linesPerBuffer);

                ulong payloadBytes = QueryStreamPayloadSize();
                if (payloadBytes == 0)
                {
                    long camHeight = 1;
                    if (_nodeMap != null && !_nodeMap.TryGetInteger("Height", out camHeight))
                        camHeight = _linesPerBuffer;
                    payloadBytes = (ulong)(Math.Max(1L, camHeight) * _pixelCount * sizeof(ushort));
                }

                // 2. Payload 크기가 바뀌었으면 DMA 버퍼 재할당, 같으면 기존 16개 버퍼 재큐잉
                EnsureNativeDmaBuffersQueued(payloadBytes);
                GenTlNative.EventFlush(_newBufferEventHandle);

                // 3. 호스트 DataStream 수집 시작 -> 수신 스레드 가동 -> 카메라 AcquisitionStart 명령
                _isAcquiring = true;
                _acqCts = new CancellationTokenSource();

                CheckGenTl(GenTlNative.DSStartAcquisition(_dsHandle, GenTlNative.ACQ_START_FLAGS_DEFAULT, GenTlNative.GENTL_INFINITE), "DSStartAcquisition");

                _acqThread = new Thread(() => NativeAcquisitionLoop(_acqCts.Token))
                {
                    Name = "OctoPlusGenTlAcqThread",
                    IsBackground = true,
                    Priority = ThreadPriority.Highest
                };
                _acqThread.Start();

                _nodeMap?.TrySetInteger("TLParamsLocked", 1);
                _nodeMap?.TryExecuteCommand("AcquisitionStart");
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Spectrometer] StartAcquisition Failed: {ex.Message}");
                StopAcquisition();
                throw;
            }
        }

        public void StopAcquisition()
        {
            if (!_isOpen) return;
            bool wasAcquiring = _isAcquiring;
            _isAcquiring = false;

            if (!SimulationMode && wasAcquiring)
            {
                try { _acqCts?.Cancel(); } catch { }

                // EventGetData(400ms) 대기 중인 수신 스레드를 즉시 깨움
                if (_newBufferEventHandle != IntPtr.Zero)
                {
                    try { GenTlNative.EventKill(_newBufferEventHandle); } catch { }
                }

                if (_acqThread != null && _acqThread.IsAlive)
                {
                    try { _acqThread.Join(500); } catch { }
                }
                _acqThread = null;
                _acqCts?.Dispose();
                _acqCts = null;

                // 카메라 스트리밍 중단 -> 호스트 DataStream 중단 -> 잔여 DMA 큐 전체 Flush
                try { _nodeMap?.TryExecuteCommand("AcquisitionStop"); } catch { }
                try { _nodeMap?.TrySetInteger("TLParamsLocked", 0); } catch { }

                if (_dsHandle != IntPtr.Zero)
                {
                    int stopErr = GenTlNative.DSStopAcquisition(_dsHandle, GenTlNative.ACQ_STOP_FLAGS_DEFAULT);
                    if (stopErr != GenTlNative.GC_ERR_SUCCESS)
                        GenTlNative.DSStopAcquisition(_dsHandle, GenTlNative.ACQ_STOP_FLAGS_KILL);

                    GenTlNative.DSFlushQueue(_dsHandle, GenTlNative.ACQ_QUEUE_ALL_DISCARD);
                }

                if (_newBufferEventHandle != IntPtr.Zero)
                {
                    GenTlNative.EventFlush(_newBufferEventHandle);
                }
            }

            _accumulatedLines = 0;
            _frameReadySignal?.Dispose();
            _frameReadySignal = null;
        }

        /// <summary>
        /// 1D Live 프리뷰 및 Background 측정용 단일 스펙트럼 수신
        /// </summary>
        public bool FetchSingleLine(ushort[] buffer, int timeoutMs = 400)
        {
            if (!_isOpen || buffer == null || buffer.Length < _pixelCount) return false;

            if (SimulationMode)
            {
                ushort[] src = _simFringeBank[Interlocked.Increment(ref _simCursor) & (SimVariationCount - 1)];
                Buffer.BlockCopy(src, 0, buffer, 0, _pixelCount * sizeof(ushort));
                return true;
            }

            SemaphoreSlim sig = _frameReadySignal;
            if (sig == null || !sig.Wait(timeoutMs))
                return false;

            lock (_ringLock)
            {
                if (_readIndex >= _writeIndex) return false;
                ushort[] slot = _ringBuffer[_readIndex % RingCapacity];
                Buffer.BlockCopy(slot, 0, buffer, 0, _pixelCount * sizeof(ushort));
                _readIndex++;
                return true;
            }
        }

        /// <summary>
        /// 외부 트리거 기반 B-Scan 1프레임(xLines + flybackSamples 라인) 일괄 수신
        /// </summary>
        public bool FetchFrameLines(ushort[][] frameLines, int lineCount, int timeoutMs = 2000)
        {
            if (!_isOpen || frameLines == null || frameLines.Length < lineCount) return false;

            if (SimulationMode)
            {
                int lineBytes = _pixelCount * sizeof(ushort);
                int baseIdx = Interlocked.Add(ref _simCursor, lineCount);
                for (int l = 0; l < lineCount; l++)
                {
                    ushort[] src = _simFringeBank[(baseIdx + l) & (SimVariationCount - 1)];
                    Buffer.BlockCopy(src, 0, frameLines[l], 0, lineBytes);
                }
                return true;
            }

            SemaphoreSlim sig = _frameReadySignal;
            if (sig == null || !sig.Wait(timeoutMs))
                return false;

            lock (_ringLock)
            {
                if (_readIndex >= _writeIndex) return false;
                ushort[] slot = _ringBuffer[_readIndex % RingCapacity];
                int lineBytes = _pixelCount * sizeof(ushort);
                int maxCopyLines = Math.Min(lineCount, slot.Length / _pixelCount);

                for (int l = 0; l < maxCopyLines; l++)
                {
                    Buffer.BlockCopy(slot, l * lineBytes, frameLines[l], 0, lineBytes);
                }

                _readIndex++;
                return true;
            }
        }

        /// <summary>
        /// 완성된 1프레임(_linesPerBuffer 라인)의 네이티브 포인터를 링 버퍼 슬롯에 무할당 고속 복사
        /// </summary>
        public unsafe void OnNativeBufferReceived(IntPtr pRawUshortData, int linesInBuffer)
        {
            if (!_isAcquiring || pRawUshortData == IntPtr.Zero) return;

            int samplesToCopy = Math.Min(linesInBuffer, _linesPerBuffer) * _pixelCount;
            long bytesToCopy = (long)samplesToCopy * sizeof(ushort);

            lock (_ringLock)
            {
                if (_ringBuffer == null) return;

                int slotIdx = _writeIndex % RingCapacity;
                fixed (ushort* pDst = _ringBuffer[slotIdx])
                {
                    Buffer.MemoryCopy((void*)pRawUshortData, pDst, bytesToCopy, bytesToCopy);
                }
                _writeIndex++;

                if (_writeIndex - _readIndex > RingCapacity)
                {
                    _readIndex = _writeIndex - RingCapacity;
                }
                else
                {
                    try { _frameReadySignal?.Release(); } catch (SemaphoreFullException) { } catch (ObjectDisposedException) { }
                }
            }
        }

        private unsafe void NativeAcquisitionLoop(CancellationToken token)
        {
            int bytesPerLine = _pixelCount * sizeof(ushort);

            while (!token.IsCancellationRequested && _isAcquiring)
            {
                ulong evtSize = (ulong)sizeof(GenTlNative.EventNewBufferData);
                int err = GenTlNative.EventGetData(_newBufferEventHandle, out GenTlNative.EventNewBufferData evtData, ref evtSize, NativeEventTimeoutMs);

                if (err == GenTlNative.GC_ERR_TIMEOUT)
                    continue;

                if (err == GenTlNative.GC_ERR_ABORT || !_isAcquiring || token.IsCancellationRequested)
                    break;

                if (err != GenTlNative.GC_ERR_SUCCESS || evtData.BufferHandle == IntPtr.Zero)
                    continue;

                IntPtr hBuf = evtData.BufferHandle;
                try
                {
                    ulong bSize = sizeof(byte);
                    if (GenTlNative.DSGetBufferInfoBool8(_dsHandle, hBuf, GenTlNative.BUFFER_INFO_IS_INCOMPLETE, out _, out byte isIncomplete, ref bSize) == GenTlNative.GC_ERR_SUCCESS &&
                        isIncomplete != 0)
                    {
                        continue; // USB 패킷 손실로 불완전한 버퍼는 폐기 후 즉시 재큐잉
                    }

                    ulong ptrSize = (ulong)IntPtr.Size;
                    if (GenTlNative.DSGetBufferInfoPtr(_dsHandle, hBuf, GenTlNative.BUFFER_INFO_BASE, out _, out IntPtr basePtr, ref ptrSize) != GenTlNative.GC_ERR_SUCCESS ||
                        basePtr == IntPtr.Zero)
                    {
                        continue;
                    }

                    ulong u64Size = sizeof(ulong);
                    if (GenTlNative.DSGetBufferInfoUInt64(_dsHandle, hBuf, GenTlNative.BUFFER_INFO_SIZE_FILLED, out _, out ulong filledBytes, ref u64Size) != GenTlNative.GC_ERR_SUCCESS ||
                        filledBytes == 0)
                    {
                        u64Size = sizeof(ulong);
                        GenTlNative.DSGetBufferInfoUInt64(_dsHandle, hBuf, GenTlNative.BUFFER_INFO_SIZE, out _, out filledBytes, ref u64Size);
                    }

                    int receivedLines = (int)(filledBytes / (ulong)bytesPerLine);
                    if (receivedLines <= 0) continue;

                    // 카메라 버퍼가 이미 _linesPerBuffer 이상 묶여 올라오면 스테이징 없이 곧바로 링 버퍼 기록
                    if (_accumulatedLines == 0 && receivedLines == _linesPerBuffer)
                    {
                        OnNativeBufferReceived(basePtr, _linesPerBuffer);
                    }
                    else
                    {
                        // 라인 단위로 쪼개져 올라오거나 크기가 다르면 정확히 _linesPerBuffer 단위로 조립해 전달
                        int srcLineOffset = 0;
                        while (srcLineOffset < receivedLines && _isAcquiring)
                        {
                            int needed = _linesPerBuffer - _accumulatedLines;
                            int chunkLines = Math.Min(needed, receivedLines - srcLineOffset);
                            long chunkBytes = (long)chunkLines * bytesPerLine;

                            byte* pSrc = (byte*)basePtr + ((long)srcLineOffset * bytesPerLine);
                            fixed (ushort* pAccBase = _lineAccumulator)
                            {
                                byte* pDst = (byte*)(pAccBase + (_accumulatedLines * _pixelCount));
                                Buffer.MemoryCopy(pSrc, pDst, chunkBytes, chunkBytes);
                            }

                            _accumulatedLines += chunkLines;
                            srcLineOffset += chunkLines;

                            if (_accumulatedLines >= _linesPerBuffer)
                            {
                                fixed (ushort* pAccFull = _lineAccumulator)
                                {
                                    OnNativeBufferReceived((IntPtr)pAccFull, _linesPerBuffer);
                                }
                                _accumulatedLines = 0;
                            }
                        }
                    }
                }
                finally
                {
                    if (_isAcquiring && _dsHandle != IntPtr.Zero)
                    {
                        GenTlNative.DSQueueBuffer(_dsHandle, hBuf);
                    }
                }
            }
        }

        private void ConfigureSensorParameters()
        {
            if (_nodeMap == null || !_nodeMap.IsXmlLoaded) return;

            _nodeMap.TrySetInteger("TLParamsLocked", 0);
            _nodeMap.TrySetInteger("Width", _pixelCount);

            // 12-bit unpacked (16-bit ushort 컨테이너) 우선 설정
            if (!_nodeMap.TrySetEnum("PixelFormat", "Mono12", "Mono16", "Mono10"))
            {
                _nodeMap.TrySetEnum("SensorBitDepth", "Bpp12", "Bit12", "12");
            }

            // Line Rate (Hz) 또는 Line Period (us / ns) 설정
            if (!_nodeMap.TrySetFloat("AcquisitionLineRate", _lineRateHz) &&
                !_nodeMap.TrySetFloat("AcquisitionLineRateAbs", _lineRateHz))
            {
                double periodUs = 1_000_000.0 / _lineRateHz;
                string periodNode = _nodeMap.HasNode("LinePeriod") ? "LinePeriod" : "LinePeriodUs";
                double scaledPeriod = ScaleMicrosecondsToNodeUnit(periodUs, _nodeMap.GetNodeUnit(periodNode));
                _nodeMap.TrySetFloat(periodNode, scaledPeriod);
            }

            // Exposure / Integration Time (소수점 마이크로초 정밀도 반영, 예: 3.33us)
            string[] expCandidates = { "ExposureTime", "ExposureTimeAbs", "IntegrationTime" };
            foreach (string expNode in expCandidates)
            {
                if (_nodeMap.HasNode(expNode))
                {
                    double scaledExp = ScaleMicrosecondsToNodeUnit(_exposureUs, _nodeMap.GetNodeUnit(expNode));
                    if (_nodeMap.TrySetFloat(expNode, scaledExp))
                    {
                        Console.WriteLine($"[Spectrometer] {expNode} set to {_exposureUs:F2} us (NodeValue: {scaledExp:F2})");
                        break;
                    }
                }
            }
        }

        private static double ScaleMicrosecondsToNodeUnit(double valueUs, string unit)
        {
            if (string.IsNullOrWhiteSpace(unit)) return valueUs;
            if (unit.Equals("ns", StringComparison.OrdinalIgnoreCase)) return valueUs * 1000.0;
            if (unit.Equals("ms", StringComparison.OrdinalIgnoreCase)) return valueUs / 1000.0;
            if (unit.Equals("s", StringComparison.OrdinalIgnoreCase)) return valueUs / 1_000_000.0;
            return valueUs; // 기본 GenICam SFNC 표준 단위는 "us"
        }

        private ulong QueryStreamPayloadSize()
        {
            if (_dsHandle == IntPtr.Zero) return 0;
            ulong u64Size = sizeof(ulong);
            if (GenTlNative.DSGetInfoUInt64(_dsHandle, GenTlNative.STREAM_INFO_PAYLOAD_SIZE, out _, out ulong payload, ref u64Size) == GenTlNative.GC_ERR_SUCCESS)
                return payload;
            return 0;
        }

        private void EnsureNativeDmaBuffersQueued(ulong requiredPayloadBytes)
        {
            GenTlNative.DSFlushQueue(_dsHandle, GenTlNative.ACQ_QUEUE_ALL_DISCARD);

            if (_nativeBuffers.Count != NativeDmaBufferCount || _allocatedPayloadBytes != requiredPayloadBytes)
            {
                RevokeNativeDmaBuffers();

                for (int i = 0; i < NativeDmaBufferCount; i++)
                {
                    CheckGenTl(GenTlNative.DSAllocAndAnnounceBuffer(_dsHandle, requiredPayloadBytes, (IntPtr)i, out IntPtr hBuf), "DSAllocAndAnnounceBuffer");
                    _nativeBuffers.Add(hBuf);
                }
                _allocatedPayloadBytes = requiredPayloadBytes;
            }

            for (int i = 0; i < _nativeBuffers.Count; i++)
            {
                CheckGenTl(GenTlNative.DSQueueBuffer(_dsHandle, _nativeBuffers[i]), "DSQueueBuffer");
            }
        }

        private void RevokeNativeDmaBuffers()
        {
            if (_dsHandle != IntPtr.Zero && _nativeBuffers.Count > 0)
            {
                try { GenTlNative.DSFlushQueue(_dsHandle, GenTlNative.ACQ_QUEUE_ALL_DISCARD); } catch { }
                foreach (IntPtr hBuf in _nativeBuffers)
                {
                    if (hBuf != IntPtr.Zero)
                    {
                        try { GenTlNative.DSRevokeBuffer(_dsHandle, hBuf, out _, out _); } catch { }
                    }
                }
            }
            _nativeBuffers.Clear();
            _allocatedPayloadBytes = 0;
        }

        private void AllocateRingBuffer(int samplesPerSlot)
        {
            lock (_ringLock)
            {
                if (_ringBuffer == null || _ringBuffer[0] == null || _ringBuffer[0].Length != samplesPerSlot)
                {
                    _ringBuffer = new ushort[RingCapacity][];
                    for (int i = 0; i < RingCapacity; i++)
                        _ringBuffer[i] = new ushort[samplesPerSlot];
                }

                _writeIndex = 0;
                _readIndex = 0;
                _frameReadySignal?.Dispose();
                _frameReadySignal = new SemaphoreSlim(0, RingCapacity);
            }
        }

        private void BuildSimulatedFringeBank(int pixelCount)
        {
            var rand = new Random(42);
            _simFringeBank = new ushort[SimVariationCount][];
            for (int v = 0; v < SimVariationCount; v++)
            {
                ushort[] line = new ushort[pixelCount];
                for (int i = 0; i < pixelCount; i++)
                {
                    // 상부 표면(0.25) + 하부 계면(0.62) 2층 가상 간섭 신호 및 샷 노이즈
                    double env = 0.5 * (1.0 - Math.Cos(2.0 * Math.PI * i / (pixelCount - 1)));
                    double fringe = 2000.0
                                  + env * (850.0 * Math.Cos(i * 0.25) + 420.0 * Math.Cos(i * 0.62))
                                  + rand.Next(0, 90);
                    line[i] = (ushort)Math.Max(0, Math.Min(65535, (int)fringe));
                }
                _simFringeBank[v] = line;
            }
        }

        private delegate int IndexedIdGetter(uint index, byte[] buffer, ref ulong size);

        private static string QueryIndexedId(IndexedIdGetter getter, uint index)
        {
            ulong size = 0;
            getter(index, null, ref size);
            if (size == 0) size = 256;

            byte[] buf = new byte[size];
            if (getter(index, buf, ref size) != GenTlNative.GC_ERR_SUCCESS)
                return string.Empty;

            return GenTlNative.DecodeCString(buf, size);
        }

        private void EnsureGenTlLibraryInitialized()
        {
            lock (_libInitLock)
            {
                if (_genTlLibRefCount == 0)
                {
                    CheckGenTl(GenTlNative.GCInitLib(), "GCInitLib");
                }
                _genTlLibRefCount++;
                _holdsLibRef = true;
            }
        }

        private void ReleaseGenTlLibraryIfNeeded()
        {
            if (!_holdsLibRef) return;
            lock (_libInitLock)
            {
                _holdsLibRef = false;
                _genTlLibRefCount = Math.Max(0, _genTlLibRefCount - 1);
                if (_genTlLibRefCount == 0)
                {
                    try { GenTlNative.GCCloseLib(); } catch { }
                }
            }
        }

        private static void CheckGenTl(int err, string apiName)
        {
            if (err != GenTlNative.GC_ERR_SUCCESS)
                throw new InvalidOperationException($"{apiName} failed: {GenTlNative.DescribeLastError(err)}");
        }

        public void Dispose()
        {
            StopAcquisition();

            if (!SimulationMode)
            {
                RevokeNativeDmaBuffers();

                if (_newBufferEventHandle != IntPtr.Zero && _dsHandle != IntPtr.Zero)
                {
                    try { GenTlNative.GCUnregisterEvent(_dsHandle, GenTlNative.EVENT_NEW_BUFFER); } catch { }
                    _newBufferEventHandle = IntPtr.Zero;
                }

                if (_dsHandle != IntPtr.Zero)
                {
                    try { GenTlNative.DSClose(_dsHandle); } catch { }
                    _dsHandle = IntPtr.Zero;
                }

                _remotePortHandle = IntPtr.Zero;
                _nodeMap = null;

                if (_deviceHandle != IntPtr.Zero)
                {
                    try { GenTlNative.DevClose(_deviceHandle); } catch { }
                    _deviceHandle = IntPtr.Zero;
                }

                if (_ifHandle != IntPtr.Zero)
                {
                    try { GenTlNative.IFClose(_ifHandle); } catch { }
                    _ifHandle = IntPtr.Zero;
                }

                if (_tlHandle != IntPtr.Zero)
                {
                    try { GenTlNative.TLClose(_tlHandle); } catch { }
                    _tlHandle = IntPtr.Zero;
                }

                ReleaseGenTlLibraryIfNeeded();
            }

            _isOpen = false;
        }
    }
}