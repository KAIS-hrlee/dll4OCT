using System;
using System.Threading;

namespace OctEngine_Ascan.Hardware
{
    /// <summary>
    /// Wasatch CS800-840 USB 3.0 분광기 제어 래퍼 (SDK 연동 전 가상 신호 테스트 지원)
    /// </summary>
    public class SpectrometerController : IDisposable
    {
        private int _pixelCount = 2048;
        private int _exposureUs = 5;
        private int _lineRateHz = 50000;
        private int _linesPerBuffer = 1;

        private bool _isOpen = false;
        private bool _isAcquiring = false;
        private bool _useHardwareTrigger = false;
        private readonly Random _rand = new Random();

        // SDK 핸들 (C# 래퍼 객체 또는 네이티브 IntPtr 핸들)
        private IntPtr _deviceHandle = IntPtr.Zero;

        // 고속 B-Scan 스트리밍용 사전 할당 링 버퍼 (GC 병목 및 트리거 누락 방지)
        private const int RingCapacity = 64; // 최대 64 B-Scan 프레임 버퍼링
        private ushort[][] _ringBuffer;
        private int _writeIndex = 0;
        private int _readIndex = 0;
        private SemaphoreSlim _frameReadySignal;
        private readonly object _ringLock = new object();

        // SDK 실장 전 테스트 모드 여부 (실제 SDK 연동 시 false로 전환)
        public bool SimulationMode { get; set; } = true;
        public bool IsOpen => _isOpen;

        public bool Initialize(int pixelCount, int exposureUs, int lineRateHz)
        {
            _pixelCount = pixelCount;
            _lineRateHz = Math.Max(1000, lineRateHz);

            // [중요] 센서 Readout 여유 시간(약 2us)을 확보하지 않으면 외부 트리거(PFI4)가 절반씩 누락됨
            int maxSafeExposureUs = Math.Max(1, (1_000_000 / _lineRateHz) - 2);
            if (exposureUs > maxSafeExposureUs)
            {
                Console.WriteLine($"[Spectrometer] Exposure({exposureUs}us)가 LinePeriod보다 커서 {maxSafeExposureUs}us로 자동 조정합니다.");
                exposureUs = maxSafeExposureUs;
            }
            _exposureUs = exposureUs;

            if (SimulationMode)
            {
                _isOpen = true;
                Console.WriteLine($"[Spectrometer] Simulation Mode Open (Pixels: {pixelCount}, Exp: {exposureUs}us, Rate: {lineRateHz}Hz)");
                return true;
            }

            try
            {
                // TODO [SDK API 1 - 장치 오픈 및 파라미터 설정]:
                // 1) 디바이스 검색 및 오픈 -> _deviceHandle 획득
                // 2) 센서 폭 확인 (2048 픽셀, 12-bit -> 16-bit ushort 출력 모드)
                // 3) Line Rate (_lineRateHz) 및 Integration/Exposure Time (_exposureUs) 설정

                _isOpen = true;
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Spectrometer] SDK Initialize Failed: {ex.Message}");
                _isOpen = false;
                return false;
            }
        }

        /// <summary>
        /// 트리거 모드 전환 (1D 정렬 프리뷰 시 Free-Run(false), B/C-Scan 시 External Trigger(true))
        /// </summary>
        public void SetExternalTriggerMode(bool enableHardwareTrigger)
        {
            _useHardwareTrigger = enableHardwareTrigger;
            if (SimulationMode) return;

            // TODO [SDK API 2 - 트리거 소스 변경]:
            // enableHardwareTrigger == true  -> External Line Trigger (Rising Edge, TTL)
            // enableHardwareTrigger == false -> Internal / Free-Run Mode
        }
        /// <summary>
        /// 수집 버퍼 할당 및 스트리밍 대기(Arming) 시작
        /// </summary>
        /// <param name="linesPerFrame">SDK가 한 번에 묶어 올릴 라인 수 (1D=1, 3D=xLines+flybackSamples)</param>
        /// <param name="expectedFrames">예상 총 프레임 수 (0이면 연속 스트리밍)</param>
        public void StartAcquisition(int linesPerFrame = 1, int expectedFrames = 0)
        {
            if (!_isOpen) return;
            StopAcquisition();

            _linesPerBuffer = Math.Max(1, linesPerFrame);
            AllocateRingBuffer(_linesPerBuffer * _pixelCount);
            _isAcquiring = true;

            if (SimulationMode) return;

            // TODO [SDK API 3 - 버퍼 크기(_linesPerBuffer) 지정 및 Grab Start]:
            // - SDK가 콜백(Callback) 방식이면 콜백 함수 내에서 OnNativeBufferReceived(pData, _linesPerBuffer) 호출
            // - SDK가 폴링(GetFrame) 방식이면 FetchFrameLines 내부에서 직접 호출 가능
        }
        public void StopAcquisition()
        {
            if (!_isOpen || !_isAcquiring) return;
            _isAcquiring = false;

            if (!SimulationMode)
            {
                // TODO [SDK API 4 - Grab Stop 및 내부 DMA 큐 Flush]
            }

            _frameReadySignal?.Dispose();
            _frameReadySignal = null;
        }

        /// <summary>
        /// 1D Live 프리뷰 및 Background 측정용 단일 스펙트럼 수신
        /// </summary>
        public bool FetchSingleLine(ushort[] buffer, int timeoutMs = 100)
        {
            if (!_isOpen || buffer == null || buffer.Length < _pixelCount) return false;

            if (SimulationMode)
            {
                for (int i = 0; i < _pixelCount; i++)
                {
                    double fringe = 2000 + 800 * Math.Cos(i * 0.25) + _rand.Next(0, 100);
                    buffer[i] = (ushort)Math.Max(0, Math.Min(65535, fringe));
                }
                return true;
            }

            // 1) SDK가 직접 단발 Grab(Pull) API를 제공하는 경우 여기서 바로 복사해도 됨
            // 2) 콜백 링 버퍼를 공통으로 사용하는 경우 아래 로직이 그대로 동작함
            if (_frameReadySignal == null || !_frameReadySignal.Wait(timeoutMs))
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
        /// SDK가 콜백으로 네이티브 메모리 포인터(IntPtr)를 넘겨줄 때 링 버퍼에 무할당 고속 복사하는 핸들러
        /// </summary>
        public unsafe void OnNativeBufferReceived(IntPtr pRawUshortData, int linesInBuffer)
        {
            if (!_isAcquiring || pRawUshortData == IntPtr.Zero) return;

            int samplesToCopy = Math.Min(linesInBuffer, _linesPerBuffer) * _pixelCount;
            long bytesToCopy = (long)samplesToCopy * sizeof(ushort);

            lock (_ringLock)
            {
                // 소비자가 너무 느려 버퍼가 가득 찬 경우 가장 오래된 프레임을 덮어씀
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
                    _frameReadySignal?.Release();
                }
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
                for (int l = 0; l < lineCount; l++)
                    FetchSingleLine(frameLines[l], timeoutMs);
                Thread.Sleep(5);
                return true;
            }

            // [폴링형 SDK인 경우]: 여기서 SDK의 GetNextBuffer(out IntPtr ptr, timeoutMs) 호출 후 바로 frameLines로 복사
            // [콜백형 SDK인 경우]: 아래 링 버퍼 대기 로직 그대로 사용
            if (_frameReadySignal == null || !_frameReadySignal.Wait(timeoutMs))
                return false;

            lock (_ringLock)
            {
                if (_readIndex >= _writeIndex) return false;
                ushort[] slot = _ringBuffer[_readIndex % RingCapacity];
                int lineBytes = _pixelCount * sizeof(ushort);

                for (int l = 0; l < lineCount; l++)
                {
                    Buffer.BlockCopy(slot, l * lineBytes, frameLines[l], 0, lineBytes);
                }

                _readIndex++;
                return true;
            }
        }
        private void AllocateRingBuffer(int samplesPerSlot)
        {
            if (_ringBuffer == null || _ringBuffer[0] == null || _ringBuffer[0].Length != samplesPerSlot)
            {
                _ringBuffer = new ushort[RingCapacity][];
                for (int i = 0; i < RingCapacity; i++)
                    _ringBuffer[i] = new ushort[samplesPerSlot];
            }

            _writeIndex = 0;
            _readIndex = 0;
            _frameReadySignal = new SemaphoreSlim(0, RingCapacity);
        }
        public void Dispose()
        {
            StopAcquisition();
            if (!SimulationMode && _deviceHandle != IntPtr.Zero)
            {
                // TODO [SDK API 5 - 디바이스 핸들 Close]
                _deviceHandle = IntPtr.Zero;
            }
            _isOpen = false;
        }
    }
}