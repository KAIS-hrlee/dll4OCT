using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using System.Xml.Linq;
using MathNet.Numerics;
using MathNet.Numerics.IntegralTransforms;
using MathNet.Numerics.Providers.FourierTransform;
using OctEngine_Ascan.Hardware;
using OctEngine_Ascan.Interfaces;
using OctEngine_Ascan.Models;

namespace OctEngine_Ascan.Interfaces
{
    /// <summary>
    /// 광원(RS-232 SLD) 또는 광감쇠기(NI AO Thorlabs V800 / DIO 셔터) 공통 제어 인터페이스
    /// </summary>
    public interface IOctLightController : IDisposable
    {
        bool IsConnected { get; }
        bool SetEmission(bool on);
        bool SetIntensity(int percent);
    }
}

namespace OctEngine_Ascan.Engines
{
    /// <summary>
    /// Wasatch(OctoPlus) USB3 분광기 + NI-USB-6211(갈보/트리거) + Intel MKL 병렬 DSP 엔진
    /// </summary>
    public class HardwareOctEngine : IOctAcquisitionEngine
    {
        public event EventHandler<AscanDataEventArgs> AscanReceived;
        public event EventHandler<BscanDataEventArgs> BscanReceived;

        /// <summary>연속 2D B-Scan 라이브 모드 전용 프레임 이벤트 (볼륨 스캔 진행률 로그와 분리)</summary>
        public event EventHandler<BscanDataEventArgs> LiveBscanReceived;

        /// <summary>Release 빌드에서도 상위 WPF 로그창으로 초기화·경고·벤치마크 메시지를 전달하는 이벤트</summary>
        public event Action<string> LogGenerated;

        private bool _isInitialized = false;
        private volatile bool _isLive = false;
        private volatile bool _isLiveBScan = false;
        private volatile bool _isVolumeScanning = false;

        private int _spectrumSize = 2048;
        private int _lineRateHz = 50000;
        private int _flybackSamples = 64;
        private int _maxDspThreads = 0; // 0이면 (논리코어 - 2) 자동 배분

        private CancellationTokenSource _liveCts;
        private CancellationTokenSource _volumeScanCts;
        private readonly object _scanCancelLock = new object();

        // Setup.xml 연동 파라미터
        private bool _specSimMode = true;
        private double _calibC0 = 800.0;
        private double _calibC1 = 80.0 / 2047.0;
        private double _calibC2 = 0.0;
        private double _calibC3 = 0.0;
        private string _configuredRemapPath = string.Empty;
        private bool _invertRemapPhase = false;

        // Lock-Free 원자적 교체용 보간 테이블 묶음
        private sealed class ResamplingLut
        {
            public readonly int[] Map;
            public readonly float[] Frac;

            public ResamplingLut(int[] map, float[] frac)
            {
                Map = map;
                Frac = frac;
            }
        }

        private volatile ResamplingLut _resamplingLut;
        private double[] _baseDispersionPhase; // remap.txt 2번째 줄 픽셀별 고정 분산 위상(rad)
        private volatile Complex32[] _windowDispersionTable;
        private float[] _backgroundSpectrum;
        private byte[] _processedAscanBuffer;

        // 기본 시리얼 광원 어댑터 (추후 NI AO 광감쇠기 등으로 교체 가능)
        private sealed class SerialLdPdLightAdapter : IOctLightController
        {
            public LdPdController Inner { get; private set; } = new LdPdController();
            public bool IsConnected { get; private set; }

            public bool Connect(string portName, int baudRate)
            {
                Inner?.Disconnect();
                Inner = new LdPdController();
                IsConnected = Inner.Connect(portName, baudRate);
                return IsConnected;
            }

            public bool Connect(string portName, int baudRate, out string detailLog)
            {
                if (Inner == null) Inner = new LdPdController();
                IsConnected = Inner.Connect(portName, baudRate, out detailLog);
                return IsConnected;
            }

            public bool SetEmission(bool on)
            {
                if (Inner == null) return false;
                Inner.SetLaserOnOff(on);
                return true;
            }

            public bool SetIntensity(int percent)
            {
                if (Inner == null) return false;
                Inner.SetIntensity(percent);
                return true;
            }

            public void Dispose()
            {
                Inner?.Disconnect();
                IsConnected = false;
            }
        }

        // 하드웨어 컨트롤러
        private SerialLdPdLightAdapter _serialLight;
        private IOctLightController _light;
        private GalvoController _galvo;
        private SpectrometerController _spectrometer;

        /// <summary>마지막 초기화 또는 하드웨어 오류 메시지</summary>
        public string LastError { get; private set; } = string.Empty;

        /// <summary>2차·3차 수치 분산 보상 미세 조정 계수 (remap.txt 기본 위상 위에 합산됨)</summary>
        public double DispersionA2 { get; private set; } = 0.0;
        public double DispersionA3 { get; private set; } = 0.0;

        /// <summary>로그 스케일 다이나믹 레인지 윈도우 [MinDb ~ MaxDb] -> [0 ~ 255]</summary>
        public double MinDb { get; set; } = 66.0;
        public double MaxDb { get; set; } = 118.0;

        /// <summary>FFT 직후 z=0 최상단 잔류 DC 자기상관 아티팩트를 0으로 마스킹할 픽셀 수</summary>
        public int DcCutoffBins { get; set; } = 12;

        /// <summary>스펙트럼 저주파 광원 포락선(SLD Gaussian Envelope) 및 DC 드리프트 실시간 제거 여부</summary>
        public bool EnableSpectralHighpass { get; set; } = true;

        /// <summary>슬라이딩 평균 Highpass 반폭 (기본 64 -> 129px 평균 차감, z &lt; 16 저주파만 선택 억제)</summary>
        public int HighpassHalfWindow { get; set; } = 64;

        /// <summary>광학계 공기 중 축 방향 최대 촬영 깊이 (default.json 실전 스펙: 2.6 mm)</summary>
        public double AxialRangeMm { get; set; } = 2.6;

        /// <summary>외부 실측 교정 테이블(remap.txt) 적용 여부 및 파일 경로</summary>
        public bool IsExternalRemapLoaded { get; private set; } = false;
        public string LoadedRemapPath { get; private set; } = string.Empty;

        /// <summary>true(권장): FFT 유효 깊이(1024 byte) 출력 / false: 레거시 2배 복사(2048 byte) 출력</summary>
        public bool UseHalfDepthOutput { get; set; } = true;

        public int OutputDepthSize => UseHalfDepthOutput ? (_spectrumSize / 2) : _spectrumSize;
        public int EffectiveDspThreads => _maxDspThreads > 0 ? _maxDspThreads : Math.Max(1, Environment.ProcessorCount - 2);

        public bool IsNativeMklActive { get; private set; }
        public bool IsLive => _isLive;
        public bool IsLiveBScan => _isLiveBScan;
        public bool IsVolumeScanning => _isVolumeScanning;
        public bool IsGalvoReady => _galvo != null && _galvo.IsInitialized;

        // Parallel.For 스레드별 무할당 작업 버퍼 (누적합 Highpass 버퍼 포함)
        private sealed class DspThreadBuffer
        {
            public readonly float[] KSpec;
            public readonly float[] PrefixSum;
            public readonly Complex32[] FftBuffer;

            public DspThreadBuffer(int spectrumSize)
            {
                KSpec = new float[spectrumSize];
                PrefixSum = new float[spectrumSize + 1];
                FftBuffer = new Complex32[spectrumSize];
            }
        }

        private void Log(string msg)
        {
            Console.WriteLine(msg);
            Trace.WriteLine(msg);
            LogGenerated?.Invoke(msg);
        }

        public bool Initialize(int depthPoints = 2048)
        {
            ReleaseHardwareResources();

            LastError = string.Empty;
            _spectrumSize = Math.Max(256, depthPoints);
            _backgroundSpectrum = new float[_spectrumSize];
            _baseDispersionPhase = new double[_spectrumSize];
            _processedAscanBuffer = new byte[OutputDepthSize];

            // 0. Intel MKL 네이티브 FFT 활성화 (개별 FFT는 단일 스레드, B-Scan 라인 단위로 C# 병렬화)
            IsNativeMklActive = Control.TryUseNativeMKL();
            Control.MaxDegreeOfParallelism = 1;
            Log($"[DSP] Native MKL Active: {IsNativeMklActive} (Provider: {FourierTransformControl.Provider}, Threads: {EffectiveDspThreads})");

            try
            {
                // 1. Setup.xml 설정 로드
                string comPort = "COM4";
                int baudRate = 115200;
                double exposure = 3.33;
                int lineRate = 50000;
                string daqDevice = "Dev1";
                double galvoMaxVoltage = 5.0;

                LoadSetupXml(ref comPort, ref baudRate, ref exposure, ref lineRate, ref daqDevice, ref galvoMaxVoltage, ref _flybackSamples);
                _lineRateHz = Math.Max(1000, lineRate);
                _processedAscanBuffer = new byte[OutputDepthSize];

                // 2. 외부 실측 교정 파일(remap.txt)이 지정되어 있으면 우선 적용, 없으면 C0~C3 다항식 적용
                bool remapApplied = false;
                if (!string.IsNullOrWhiteSpace(_configuredRemapPath))
                {
                    remapApplied = LoadRemapFile(_configuredRemapPath, _invertRemapPhase);
                }

                if (!remapApplied)
                {
                    ResetToPolynomialCalibration();
                }

                // 3. 기본 시리얼 광원(SLD) 연결 (실패 시에도 스캐너/분광기 구동 가능하도록 경고만 기록)
                _serialLight = new SerialLdPdLightAdapter();
                _light = _serialLight;
                if (_serialLight.Connect(comPort, baudRate))
                {
                    _light.SetIntensity(50);
                    _light.SetEmission(false);
                }
                else
                {
                    Log($"[Warning] LDPD Laser Port({comPort}) Connect Failed.");
                }

                // 4. NI-USB-6211 갈보 및 트리거 초기화
                _galvo = new GalvoController();
                if (!_galvo.Initialize(daqDevice, galvoMaxVoltage, _lineRateHz))
                {
                    LastError = $"NI-DAQ Galvo({daqDevice}) 초기화 실패 (NI MAX 디바이스명을 확인하세요).";
                    Log($"[Error] {LastError}");
                    return false;
                }

                // 5. USB 3.0 분광기 초기화
                _spectrometer = new SpectrometerController
                {
                    SimulationMode = _specSimMode
                };
                _spectrometer.LogGenerated += msg => Log(msg);

                if (!_spectrometer.Initialize(_spectrumSize, exposure, _lineRateHz))
                {
                    LastError = string.IsNullOrWhiteSpace(_spectrometer.LastError)
                        ? "USB 3.0 분광기 초기화 실패."
                        : _spectrometer.LastError;
                    Log($"[Error] 분광기 초기화 실패: {LastError}");
                    return false;
                }

                _isInitialized = true;
                return true;
            }
            catch (Exception ex)
            {
                LastError = ex.Message;
                Log($"[Error] Hardware Initialization Failed: {ex.Message}");
                _isInitialized = false;
                return false;
            }
        }

        /// <summary>
        /// 외부 광원·광감쇠기(예: NI AO Thorlabs V800 또는 DIO 셔터) 컨트롤러로 런타임 교체
        /// </summary>
        public void SetCustomLightController(IOctLightController customController)
        {
            if (customController == null) return;
            _light?.Dispose();
            _light = customController;
            Log($"[Light] Custom Light Controller attached: {customController.GetType().Name}");
        }

        /// <summary>
        /// 기존 장비 규격의 2줄 CSV 교정 파일(1줄: k-리샘플링 인덱스, 2줄: 픽셀별 분산 위상 rad) 로드
        /// </summary>
        public bool LoadRemapFile(string filePath, bool invertPhase = false)
        {
            if (string.IsNullOrWhiteSpace(filePath)) return false;

            try
            {
                string resolvedPath = Path.IsPathRooted(filePath)
                    ? filePath
                    : Path.Combine(AppDomain.CurrentDomain.BaseDirectory, filePath);

                if (!File.Exists(resolvedPath))
                {
                    Log($"[DSP Warning] Remap 파일을 찾을 수 없어 다항식(C0~C3) 모드를 유지합니다: {resolvedPath}");
                    return false;
                }

                var validLines = new List<string>(2);
                foreach (string rawLine in File.ReadLines(resolvedPath))
                {
                    string trimmed = rawLine?.Trim();
                    if (string.IsNullOrEmpty(trimmed) || trimmed.StartsWith("#") || trimmed.StartsWith("//"))
                        continue;
                    validLines.Add(trimmed);
                    if (validLines.Count >= 2) break;
                }

                if (validLines.Count == 0)
                {
                    Log($"[DSP Warning] Remap 파일이 비어 있습니다: {resolvedPath}");
                    return false;
                }

                char[] delimiters = { ',', ';', '\t', ' ' };
                var inv = CultureInfo.InvariantCulture;

                string[] idxTokens = validLines[0].Split(delimiters, StringSplitOptions.RemoveEmptyEntries);
                if (idxTokens.Length != _spectrumSize)
                {
                    Log($"[DSP Warning] Remap 1번째 줄 개수({idxTokens.Length})가 분광기 픽셀 수({_spectrumSize})와 달라 적용을 건너뜁니다.");
                    return false;
                }

                int[] newMap = new int[_spectrumSize];
                float[] newFrac = new float[_spectrumSize];
                double maxIdx = _spectrumSize - 1.0;

                for (int i = 0; i < _spectrumSize; i++)
                {
                    if (!double.TryParse(idxTokens[i], NumberStyles.Float, inv, out double rawPos))
                        rawPos = i;

                    double clamped = Math.Max(0.0, Math.Min(maxIdx, rawPos));
                    int baseIdx = (int)Math.Floor(clamped);
                    double frac = clamped - baseIdx;

                    if (baseIdx >= _spectrumSize - 1)
                    {
                        baseIdx = _spectrumSize - 2;
                        frac = 1.0;
                    }

                    newMap[i] = baseIdx;
                    newFrac[i] = (float)frac;
                }

                double[] newBasePhase = new double[_spectrumSize];
                bool hasPhaseLine = false;

                if (validLines.Count >= 2)
                {
                    string[] phaseTokens = validLines[1].Split(delimiters, StringSplitOptions.RemoveEmptyEntries);
                    if (phaseTokens.Length == _spectrumSize)
                    {
                        double sign = invertPhase ? -1.0 : 1.0;
                        for (int i = 0; i < _spectrumSize; i++)
                        {
                            if (double.TryParse(phaseTokens[i], NumberStyles.Float, inv, out double phi))
                                newBasePhase[i] = sign * phi;
                        }
                        hasPhaseLine = true;
                    }
                    else
                    {
                        Log($"[DSP Warning] Remap 2번째 줄 분산 위상 개수({phaseTokens.Length}) 불일치 -> 위상 0으로 초기화합니다.");
                    }
                }

                _resamplingLut = new ResamplingLut(newMap, newFrac);
                _baseDispersionPhase = newBasePhase;
                _invertRemapPhase = invertPhase;
                IsExternalRemapLoaded = true;
                LoadedRemapPath = resolvedPath;

                RebuildWindowDispersionTable(_spectrumSize, DispersionA2, DispersionA3);
                Log($"[DSP] 외부 실측 교정 LUT 로드 완료: {Path.GetFileName(resolvedPath)} (PhaseIncluded: {hasPhaseLine}, Invert: {invertPhase})");
                return true;
            }
            catch (Exception ex)
            {
                Log($"[DSP Error] Remap 파일 로드 실패: {ex.Message}");
                return false;
            }
        }

        /// <summary>
        /// 외부 remap.txt 대신 Setup.xml의 성적서 다항식(C0~C3) 교정 테이블로 복귀
        /// </summary>
        public void ResetToPolynomialCalibration()
        {
            _baseDispersionPhase = new double[_spectrumSize];
            IsExternalRemapLoaded = false;
            LoadedRemapPath = string.Empty;

            InitKSpaceResamplingMap(_spectrumSize, _calibC0, _calibC1, _calibC2, _calibC3);
            RebuildWindowDispersionTable(_spectrumSize, DispersionA2, DispersionA3);
        }

        public bool CaptureBackground(int numAverages = 16)
        {
            if (!_isInitialized || _isVolumeScanning) return false;

            bool resumeSpotLive = _isLive && !_isLiveBScan;
            if (_isLive) StopLive();

            try
            {
                _light?.SetEmission(true);
                _galvo?.MoveToSpot(0, 0);
                _spectrometer.SetExternalTriggerMode(false);
                _spectrometer.StartAcquisition(1, 0);
                Thread.Sleep(40);

                ushort[] rawSpectrum = new ushort[_spectrumSize];
                double[] accumSpectrum = new double[_spectrumSize];

                int validFrames = 0;
                for (int avg = 0; avg < numAverages; avg++)
                {
                    if (_spectrometer.FetchSingleLine(rawSpectrum))
                    {
                        for (int i = 0; i < _spectrumSize; i++)
                            accumSpectrum[i] += rawSpectrum[i];
                        validFrames++;
                    }
                    Thread.Sleep(4);
                }

                _spectrometer.StopAcquisition();
                _light?.SetEmission(false);

                if (validFrames > 0)
                {
                    float[] newBg = new float[_spectrumSize];
                    for (int i = 0; i < _spectrumSize; i++)
                        newBg[i] = (float)(accumSpectrum[i] / validFrames);

                    _backgroundSpectrum = newBg;
                    return true;
                }
                return false;
            }
            catch (Exception ex)
            {
                Log($"[DSP Warning] CaptureBackground failed: {ex.Message}");
                return false;
            }
            finally
            {
                if (resumeSpotLive)
                    StartLive();
            }
        }

        public void ClearBackground()
        {
            _backgroundSpectrum = new float[_spectrumSize];
        }

        /// <summary>
        /// 1D Spot A-Scan 정렬 프리뷰 시작 (갈보 원점 고정 + 내부 Free-Run 폴링)
        /// </summary>
        public void StartLive()
        {
            if (!_isInitialized || _isVolumeScanning) return;
            if (_isLive) StopLive();

            _galvo?.MoveToSpot(0, 0);
            _spectrometer.SetExternalTriggerMode(false);
            _spectrometer.StartAcquisition(1, 0);
            _light?.SetEmission(true);

            _isLive = true;
            _isLiveBScan = false;
            _liveCts = new CancellationTokenSource();
            CancellationToken token = _liveCts.Token;
            Task.Run(() => SpotLiveAcquisitionLoop(token), token);
        }

        /// <summary>
        /// 실시간 연속 2D B-Scan 라이브 프리뷰 시작 (갈보 연속 왕복 + 외부 트리거 B-Scan 스트리밍)
        /// </summary>
        public void StartLiveBScan(short startX = -16000, short endX = 16000, short fixedY = 0, int xLines = 512)
        {
            if (!_isInitialized || _isVolumeScanning) return;
            if (_isLive) StopLive();

            xLines = Math.Max(64, Math.Min(2048, xLines));
            int totalTriggerLines = xLines + _flybackSamples;

            _light?.SetEmission(true);
            _spectrometer.SetExternalTriggerMode(true);
            _spectrometer.StartAcquisition(linesPerFrame: totalTriggerLines, expectedFrames: 0);
            _galvo.StartContinuousBScan(startX, endX, fixedY, xLines, _flybackSamples);

            _isLive = true;
            _isLiveBScan = true;
            _liveCts = new CancellationTokenSource();
            CancellationToken token = _liveCts.Token;
            Task.Run(() => LiveBscanAcquisitionLoop(xLines, totalTriggerLines, token), token);

            Log($"[LIVE B-SCAN] 연속 단면 스트리밍 시작 (X:{startX}~{endX}, Y:{fixedY}, Lines:{xLines})");
        }

        public void StopLive()
        {
            if (!_isLive && !_isLiveBScan) return;

            _isLive = false;
            _isLiveBScan = false;

            try { _liveCts?.Cancel(); } catch { }
            _liveCts?.Dispose();
            _liveCts = null;

            _galvo?.Stop();
            _spectrometer?.StopAcquisition();
            _light?.SetEmission(false);
        }

        /// <summary>
        /// 진행 중인 3D 볼륨 스캔 즉시 중단 (ALL Stop / E-STOP 연동용, 0.25초 이내 정지)
        /// </summary>
        public void CancelVolumeScan()
        {
            lock (_scanCancelLock)
            {
                if (!_isVolumeScanning && _volumeScanCts == null) return;
                try { _volumeScanCts?.Cancel(); } catch { }
            }

            try { _galvo?.Stop(); } catch { }
            Log("[SCAN ABORT] 볼륨 스캔 긴급 중단 신호가 전달되었습니다.");
        }

        public void MoveGalvoTo(short x, short y)
        {
            if (_galvo != null && _galvo.IsInitialized)
            {
                _galvo.MoveToSpot(x, y);
            }
        }

        // IOctAcquisitionEngine 인터페이스 호환용 기본 시그니처 유지
        public Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames)
        {
            return AcquireVolumeDataAsync(startX, endX, startY, pitchY, xLines, yFrames, CancellationToken.None);
        }

        /// <summary>
        /// 3D 볼륨 수집 및 멀티코어 MKL 병렬 변환 (CancellationToken 즉시 중단 및 코어 배분 포함)
        /// </summary>
        public async Task<byte[]> AcquireVolumeDataAsync(
            short startX, short endX, short startY, short pitchY,
            int xLines, int yFrames, CancellationToken cancellationToken)
        {
            if (!_isInitialized) throw new InvalidOperationException("Engine is not initialized.");
            if (_isLive) StopLive();

            int specSize = _spectrumSize;
            int outDepth = OutputDepthSize;
            int bscanBytes = xLines * outDepth;
            int totalTriggerLinesPerFrame = xLines + _flybackSamples;
            byte[] volumeBuffer = new byte[bscanBytes * yFrames];

            CancellationTokenSource linkedCts;
            lock (_scanCancelLock)
            {
                _volumeScanCts?.Dispose();
                _volumeScanCts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
                linkedCts = _volumeScanCts;
                _isVolumeScanning = true;
            }

            CancellationToken scanToken = linkedCts.Token;

            return await Task.Run(() =>
            {
                ushort[][] rawFrameBuffer = new ushort[totalTriggerLinesPerFrame][];
                for (int i = 0; i < totalTriggerLinesPerFrame; i++)
                    rawFrameBuffer[i] = new ushort[specSize];

                var parallelOpts = new ParallelOptions
                {
                    MaxDegreeOfParallelism = EffectiveDspThreads
                };

                var totalSw = Stopwatch.StartNew();
                var dspSw = new Stopwatch();
                int processedFrames = 0;

                using (var threadLocalBuf = new ThreadLocal<DspThreadBuffer>(() => new DspThreadBuffer(specSize)))
                {
                    try
                    {
                        scanToken.ThrowIfCancellationRequested();

                        // 1. 레이저 ON 및 분광기 외부 트리거 대기(Arming)
                        _light?.SetEmission(true);
                        _spectrometer.SetExternalTriggerMode(true);
                        _spectrometer.StartAcquisition(linesPerFrame: totalTriggerLinesPerFrame, expectedFrames: yFrames);

                        // 2. NI-DAQ 갈보 파형 + PFI4 트리거 동시 시작
                        _galvo.ExecuteVolumeScan(startX, endX, startY, pitchY, xLines, yFrames, _flybackSamples);

                        // 3. Y 프레임 루프 (250ms 분할 대기로 취소 응답 지연 최소화)
                        for (int y = 0; y < yFrames; y++)
                        {
                            scanToken.ThrowIfCancellationRequested();

                            bool ok = false;
                            int waitedMs = 0;
                            while (waitedMs < 2000 && !scanToken.IsCancellationRequested)
                            {
                                if (_spectrometer.FetchFrameLines(rawFrameBuffer, totalTriggerLinesPerFrame, timeoutMs: 250))
                                {
                                    ok = true;
                                    break;
                                }
                                waitedMs += 250;
                            }

                            scanToken.ThrowIfCancellationRequested();

                            if (!ok)
                            {
                                Log($"[Warning] Frame {y}/{yFrames} trigger acquisition timeout.");
                                break;
                            }

                            dspSw.Start();
                            int frameBaseOffset = y * bscanBytes;

                            Parallel.For(0, xLines, parallelOpts, x =>
                            {
                                DspThreadBuffer work = threadLocalBuf.Value;
                                int lineDstOffset = frameBaseOffset + (x * outDepth);
                                ProcessRawToAscan(rawFrameBuffer[x], volumeBuffer, lineDstOffset, work);
                            });
                            dspSw.Stop();
                            processedFrames++;

                            var bscanHandler = BscanReceived;
                            if (bscanHandler != null)
                            {
                                byte[] bscanSlice = new byte[bscanBytes];
                                Buffer.BlockCopy(volumeBuffer, frameBaseOffset, bscanSlice, 0, bscanBytes);
                                bscanHandler.Invoke(this, new BscanDataEventArgs(y, yFrames, xLines, outDepth, bscanSlice));
                            }
                        }

                        // 4. 예상 스캔 시간 기반 동적 타임아웃 대기
                        if (!scanToken.IsCancellationRequested)
                        {
                            int expectedScanMs = (int)Math.Ceiling(((double)totalTriggerLinesPerFrame * yFrames / Math.Max(1000, _lineRateHz)) * 1000.0) + 10000;
                            _galvo.WaitUntilDone(Math.Max(30000, expectedScanMs));
                        }
                    }
                    finally
                    {
                        _galvo?.Stop();
                        _spectrometer?.StopAcquisition();
                        _light?.SetEmission(false);

                        lock (_scanCancelLock)
                        {
                            _isVolumeScanning = false;
                            if (ReferenceEquals(_volumeScanCts, linkedCts))
                            {
                                _volumeScanCts.Dispose();
                                _volumeScanCts = null;
                            }
                        }
                    }
                }

                totalSw.Stop();
                int totalAscans = processedFrames * xLines;
                double dspSec = Math.Max(1e-6, dspSw.Elapsed.TotalSeconds);
                double dspRateKhz = (totalAscans / dspSec) / 1000.0;

                Log($"[DSP Benchmark] Volume {xLines}x{processedFrames}x{outDepth} ({volumeBuffer.Length / (1024 * 1024)}MB) | " +
                    $"Total: {totalSw.ElapsedMilliseconds}ms | Pure DSP: {dspSw.ElapsedMilliseconds}ms ({dspRateKhz:F1} kHz, MKL:{IsNativeMklActive}, LUT:{(IsExternalRemapLoaded ? "Remap" : "Poly")})");

                return volumeBuffer;
            }, scanToken);
        }

        private async Task SpotLiveAcquisitionLoop(CancellationToken token)
        {
            ushort[] rawSpectrum = new ushort[_spectrumSize];
            var work = new DspThreadBuffer(_spectrumSize);

            while (!token.IsCancellationRequested && _isLive && !_isLiveBScan)
            {
                if (_spectrometer.FetchSingleLine(rawSpectrum))
                {
                    if (_processedAscanBuffer.Length != OutputDepthSize)
                        _processedAscanBuffer = new byte[OutputDepthSize];

                    ProcessRawToAscan(rawSpectrum, _processedAscanBuffer, 0, work);
                    AscanReceived?.Invoke(this, new AscanDataEventArgs(_processedAscanBuffer, rawSpectrum));
                }

                try
                {
                    await Task.Delay(16, token).ConfigureAwait(false);
                }
                catch (TaskCanceledException)
                {
                    break;
                }
            }
        }

        private async Task LiveBscanAcquisitionLoop(int xLines, int totalTriggerLines, CancellationToken token)
        {
            int specSize = _spectrumSize;
            int outDepth = OutputDepthSize;
            int bscanBytes = xLines * outDepth;
            int centerX = xLines / 2;

            ushort[][] rawFrameBuffer = new ushort[totalTriggerLines][];
            for (int i = 0; i < totalTriggerLines; i++)
                rawFrameBuffer[i] = new ushort[specSize];

            byte[] workingBscan = new byte[bscanBytes];
            byte[] centerAscan = new byte[outDepth];

            var parallelOpts = new ParallelOptions
            {
                MaxDegreeOfParallelism = EffectiveDspThreads
            };

            var ascanThrottleSw = Stopwatch.StartNew();
            int frameIdx = 0;
            int simFrameDelayMs = Math.Max(16, (int)Math.Round((totalTriggerLines * 1000.0) / Math.Max(1000, _lineRateHz)));

            using (var threadLocalBuf = new ThreadLocal<DspThreadBuffer>(() => new DspThreadBuffer(specSize)))
            {
                while (!token.IsCancellationRequested && _isLiveBScan)
                {
                    if (!_spectrometer.FetchFrameLines(rawFrameBuffer, totalTriggerLines, timeoutMs: 400))
                        continue;

                    if (outDepth != OutputDepthSize)
                    {
                        outDepth = OutputDepthSize;
                        bscanBytes = xLines * outDepth;
                        workingBscan = new byte[bscanBytes];
                        centerAscan = new byte[outDepth];
                    }

                    Parallel.For(0, xLines, parallelOpts, x =>
                    {
                        DspThreadBuffer work = threadLocalBuf.Value;
                        ProcessRawToAscan(rawFrameBuffer[x], workingBscan, x * outDepth, work);
                    });

                    var liveHandler = LiveBscanReceived;
                    if (liveHandler != null)
                    {
                        byte[] frameCopy = new byte[bscanBytes];
                        Buffer.BlockCopy(workingBscan, 0, frameCopy, 0, bscanBytes);
                        liveHandler.Invoke(this, new BscanDataEventArgs(frameIdx, 0, xLines, outDepth, frameCopy));
                    }

                    // 2D 라이브 중에도 중앙 X 라인의 1D A-Scan 프로파일을 ~30fps로 동시 공급
                    if (AscanReceived != null && ascanThrottleSw.ElapsedMilliseconds >= 33)
                    {
                        Buffer.BlockCopy(workingBscan, centerX * outDepth, centerAscan, 0, outDepth);
                        AscanReceived.Invoke(this, new AscanDataEventArgs(centerAscan, rawFrameBuffer[centerX]));
                        ascanThrottleSw.Restart();
                    }

                    frameIdx++;

                    if (_specSimMode)
                    {
                        try
                        {
                            await Task.Delay(simFrameDelayMs, token).ConfigureAwait(false);
                        }
                        catch (TaskCanceledException)
                        {
                            break;
                        }
                    }
                }
            }
        }

        public bool ReconnectLaser(string portName, int baudRate = 115200)
        {
            try
            {
                if (_serialLight == null)
                {
                    _serialLight = new SerialLdPdLightAdapter();
                    _light = _serialLight;
                }
                return _serialLight.Connect(portName, baudRate);
            }
            catch (Exception ex)
            {
                Log($"[HardwareOctEngine] Laser reconnect failed: {ex.Message}");
                return false;
            }
        }

        public bool ReconnectLaser(string portName, int baudRate, out string detailLog)
        {
            if (_serialLight == null)
            {
                _serialLight = new SerialLdPdLightAdapter();
                _light = _serialLight;
            }
            return _serialLight.Connect(portName, baudRate, out detailLog);
        }

        public void SetLaserIntensity(int percent) => _light?.SetIntensity(percent);

        /// <summary>
        /// Raw 1라인 -> 배경 차감 -> O(N) 누적합 Highpass(DC/포락선 제거) -> k-보간 & 분산 보상 -> MKL FFT -> dB 매핑
        /// </summary>
        private void ProcessRawToAscan(ushort[] raw, byte[] dstBuffer, int dstOffset, DspThreadBuffer work)
        {
            int n = _spectrumSize;
            float[] kSpec = work.KSpec;
            float[] prefix = work.PrefixSum;
            Complex32[] fftBuffer = work.FftBuffer;

            float[] bg = _backgroundSpectrum;
            ResamplingLut lut = _resamplingLut;
            int[] map = lut.Map;
            float[] fracArr = lut.Frac;
            Complex32[] wdTable = _windowDispersionTable;

            // 1. Background 차감 및 누적합 동시 계산
            prefix[0] = 0f;
            float runningSum = 0f;
            for (int i = 0; i < n; i++)
            {
                float v = raw[i] - bg[i];
                kSpec[i] = v;
                runningSum += v;
                prefix[i + 1] = runningSum;
            }

            // 1-2. 슬라이딩 평균 Highpass 필터 (광원 가우시안 포락선 및 잔류 DC 드리프트 제거)
            if (EnableSpectralHighpass)
            {
                int hw = Math.Max(8, Math.Min(n / 4, HighpassHalfWindow));
                int maxRight = n - 1;
                for (int i = 0; i < n; i++)
                {
                    int left = (i > hw) ? (i - hw) : 0;
                    int right = (i + hw < maxRight) ? (i + hw) : maxRight;
                    float localMean = (prefix[right + 1] - prefix[left]) / (right - left + 1);
                    kSpec[i] -= localMean;
                }
            }
            else
            {
                float mean = runningSum / n;
                for (int i = 0; i < n; i++)
                    kSpec[i] -= mean;
            }

            // 2. 등간격 파수(k) 선형 보간 + Hanning Window + (실측 LUT 위상 + A2/A3) 복소 곱셈
            for (int i = 0; i < n; i++)
            {
                int idx = map[i];
                float frac = fracArr[i];

                float val1 = kSpec[idx];
                float val2 = (idx < n - 1) ? kSpec[idx + 1] : val1;
                float sample = val1 + frac * (val2 - val1);

                Complex32 wd = wdTable[i];
                fftBuffer[i] = new Complex32(sample * wd.Real, sample * wd.Imaginary);
            }

            // 3. 고속 Forward FFT
            Fourier.Forward(fftBuffer, FourierOptions.NoScaling);

            // 4. 상단 DC 마스킹 및 [MinDb ~ MaxDb] -> [0 ~ 255] 스케일링
            int half = n / 2;
            int dcCut = Math.Max(0, Math.Min(half, DcCutoffBins));
            double minDb = MinDb;
            double invDbSpan = 255.0 / Math.Max(1.0, MaxDb - minDb);

            if (UseHalfDepthOutput)
            {
                for (int i = 0; i < dcCut; i++)
                    dstBuffer[dstOffset + i] = 0;

                for (int i = dcCut; i < half; i++)
                {
                    float re = fftBuffer[i].Real;
                    float im = fftBuffer[i].Imaginary;
                    double magSq = (double)re * re + (double)im * im;
                    double logDb = 10.0 * Math.Log10(magSq + 1e-12);
                    double scaled = (logDb - minDb) * invDbSpan;

                    dstBuffer[dstOffset + i] = scaled <= 0.0 ? (byte)0 : (scaled >= 255.0 ? (byte)255 : (byte)scaled);
                }
            }
            else
            {
                for (int i = 0; i < dcCut; i++)
                {
                    int outIdx = dstOffset + (i * 2);
                    dstBuffer[outIdx] = 0;
                    dstBuffer[outIdx + 1] = 0;
                }

                for (int i = dcCut; i < half; i++)
                {
                    float re = fftBuffer[i].Real;
                    float im = fftBuffer[i].Imaginary;
                    double magSq = (double)re * re + (double)im * im;
                    double logDb = 10.0 * Math.Log10(magSq + 1e-12);
                    double scaled = (logDb - minDb) * invDbSpan;
                    byte intensity = scaled <= 0.0 ? (byte)0 : (scaled >= 255.0 ? (byte)255 : (byte)scaled);

                    int outIdx = dstOffset + (i * 2);
                    dstBuffer[outIdx] = intensity;
                    dstBuffer[outIdx + 1] = intensity;
                }
            }
        }

        private void LoadSetupXml(ref string comPort, ref int baudRate, ref double exposure, ref int lineRate,
                                  ref string daqDevice, ref double maxVoltage, ref int flybackSamples)
        {
            try
            {
                string xmlPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Setup.xml");
                if (!File.Exists(xmlPath)) CreateDefaultSetupXml(xmlPath);

                XDocument doc = XDocument.Load(xmlPath);
                XElement root = doc.Root?.Name == "Setup" ? doc.Root : doc.Root?.Element("Setup");
                if (root == null) return;

                var inv = CultureInfo.InvariantCulture;

                var lightNode = root.Element("Light");
                if (lightNode != null)
                {
                    var portElem = lightNode.Element("Port") ?? lightNode.Element("ComPort");
                    if (!string.IsNullOrWhiteSpace(portElem?.Value)) comPort = portElem.Value.Trim();
                    if (int.TryParse(lightNode.Element("BaudRate")?.Value, out int pBaud)) baudRate = pBaud;
                }

                var camNode = root.Element("Camera");
                if (camNode != null)
                {
                    if (double.TryParse(camNode.Element("Exposure")?.Value, NumberStyles.Float, inv, out double pExp)) exposure = pExp;
                    if (int.TryParse(camNode.Element("LineRate")?.Value, out int pLine)) lineRate = pLine;
                    if (bool.TryParse(camNode.Element("SimulationMode")?.Value, out bool pSim)) _specSimMode = pSim;
                    if (bool.TryParse(camNode.Element("HalfDepthOutput")?.Value, out bool pHalf)) UseHalfDepthOutput = pHalf;

                    if (double.TryParse(camNode.Element("C0")?.Value, NumberStyles.Float, inv, out double c0)) _calibC0 = c0;
                    if (double.TryParse(camNode.Element("C1")?.Value, NumberStyles.Float, inv, out double c1)) _calibC1 = c1;
                    if (double.TryParse(camNode.Element("C2")?.Value, NumberStyles.Float, inv, out double c2)) _calibC2 = c2;
                    if (double.TryParse(camNode.Element("C3")?.Value, NumberStyles.Float, inv, out double c3)) _calibC3 = c3;
                }

                var galvoNode = root.Element("Galvo");
                if (galvoNode != null)
                {
                    if (!string.IsNullOrWhiteSpace(galvoNode.Element("DeviceName")?.Value))
                        daqDevice = galvoNode.Element("DeviceName").Value.Trim();
                    if (double.TryParse(galvoNode.Element("MaxVoltage")?.Value, NumberStyles.Float, inv, out double pVolt))
                        maxVoltage = pVolt;
                    if (int.TryParse(galvoNode.Element("FlybackSamples")?.Value, out int pFly))
                        flybackSamples = pFly;
                }

                var dspNode = root.Element("Dsp");
                if (dspNode != null)
                {
                    if (double.TryParse(dspNode.Element("MinDb")?.Value, NumberStyles.Float, inv, out double minD)) MinDb = minD;
                    if (double.TryParse(dspNode.Element("MaxDb")?.Value, NumberStyles.Float, inv, out double maxD)) MaxDb = maxD;
                    if (double.TryParse(dspNode.Element("DispersionA2")?.Value, NumberStyles.Float, inv, out double a2)) DispersionA2 = a2;
                    if (double.TryParse(dspNode.Element("DispersionA3")?.Value, NumberStyles.Float, inv, out double a3)) DispersionA3 = a3;
                    if (int.TryParse(dspNode.Element("DcCutoffBins")?.Value, out int dcBins)) DcCutoffBins = dcBins;

                    if (bool.TryParse(dspNode.Element("EnableHighpass")?.Value, out bool hpOn)) EnableSpectralHighpass = hpOn;
                    if (int.TryParse(dspNode.Element("HighpassHalfWindow")?.Value, out int hpWin)) HighpassHalfWindow = Math.Max(8, hpWin);
                    if (int.TryParse(dspNode.Element("MaxDspThreads")?.Value, out int maxT)) _maxDspThreads = Math.Max(0, maxT);
                    if (double.TryParse(dspNode.Element("AxialRangeMm")?.Value, NumberStyles.Float, inv, out double axMm) && axMm > 0) AxialRangeMm = axMm;

                    string remapVal = dspNode.Element("RemapFile")?.Value?.Trim();
                    if (!string.IsNullOrEmpty(remapVal)) _configuredRemapPath = remapVal;
                    if (bool.TryParse(dspNode.Element("InvertRemapPhase")?.Value, out bool invPhase)) _invertRemapPhase = invPhase;
                }
            }
            catch (Exception ex)
            {
                Log($"[Config Error] Setup.xml loading failed: {ex.Message}");
            }
        }

        private void CreateDefaultSetupXml(string filePath)
        {
            try
            {
                XDocument defaultDoc = new XDocument(
                    new XDeclaration("1.0", "utf-8", "yes"),
                    new XElement("Setup",
                        new XElement("Light",
                            new XElement("Port", "COM4"),
                            new XElement("BaudRate", "115200")
                        ),
                        new XElement("Camera",
                            new XElement("SimulationMode", true),
                            new XElement("HalfDepthOutput", true),
                            new XElement("LineRate", 50000),
                            new XElement("Exposure", 3.33),
                            new XElement("C0", 800.0),
                            new XElement("C1", 0.03908158),
                            new XElement("C2", 0.0),
                            new XElement("C3", 0.0)
                        ),
                        new XElement("Dsp",
                            new XElement("MinDb", 66.0),
                            new XElement("MaxDb", 118.0),
                            new XElement("DispersionA2", 0.0),
                            new XElement("DispersionA3", 0.0),
                            new XElement("DcCutoffBins", 12),
                            new XElement("EnableHighpass", true),
                            new XElement("HighpassHalfWindow", 64),
                            new XElement("AxialRangeMm", 2.6),
                            new XElement("MaxDspThreads", 0),
                            new XElement("RemapFile", ""),
                            new XElement("InvertRemapPhase", false)
                        ),
                        new XElement("Galvo",
                            new XElement("DeviceName", "Dev1"),
                            new XElement("MaxVoltage", 5.0),
                            new XElement("FlybackSamples", 64)
                        )
                    )
                );
                defaultDoc.Save(filePath);
            }
            catch { }
        }

        public void SetDispersion(double a2, double a3)
        {
            DispersionA2 = a2;
            DispersionA3 = a3;
            RebuildWindowDispersionTable(_spectrumSize, a2, a3);
        }

        public void SetDynamicRange(double minDb, double maxDb)
        {
            MinDb = minDb;
            MaxDb = Math.Max(minDb + 1.0, maxDb);
        }

        private void RebuildWindowDispersionTable(int size, double a2, double a3)
        {
            if (size <= 1) return;

            var table = new Complex32[size];
            double half = (size - 1) * 0.5;
            double[] basePhi = _baseDispersionPhase;

            for (int i = 0; i < size; i++)
            {
                double w = 0.5 * (1.0 - Math.Cos(2.0 * Math.PI * i / (size - 1)));
                double u = (i - half) / half; // [-1.0, +1.0] 정규화 파수
                double lutPhase = (basePhi != null && i < basePhi.Length) ? basePhi[i] : 0.0;
                double totalPhase = lutPhase + (a2 * u * u) + (a3 * u * u * u);

                table[i] = new Complex32(
                    (float)(w * Math.Cos(totalPhase)),
                    (float)(w * Math.Sin(totalPhase)));
            }

            _windowDispersionTable = table;
        }

        private void InitKSpaceResamplingMap(int size, double c0, double c1, double c2, double c3)
        {
            int[] newMap = new int[size];
            float[] newFrac = new float[size];

            double[] kActual = new double[size];
            for (int p = 0; p < size; p++)
            {
                double lambda = c0 + p * (c1 + p * (c2 + p * c3));
                kActual[p] = 2.0 * Math.PI / Math.Max(1.0, lambda);
            }

            double kStart = kActual[0];
            double kEnd = kActual[size - 1];
            double dK = (kEnd - kStart) / (size - 1);
            bool descending = kStart > kEnd;

            int cursor = 0;
            for (int i = 0; i < size; i++)
            {
                double targetK = kStart + i * dK;

                while (cursor < size - 2 && (descending ? kActual[cursor + 1] > targetK : kActual[cursor + 1] < targetK))
                {
                    cursor++;
                }

                double denom = kActual[cursor + 1] - kActual[cursor];
                double frac = Math.Abs(denom) > 1e-15 ? (targetK - kActual[cursor]) / denom : 0.0;
                frac = Math.Max(0.0, Math.Min(1.0, frac));

                newMap[i] = cursor;
                newFrac[i] = (float)frac;
            }

            _resamplingLut = new ResamplingLut(newMap, newFrac);
        }

        private void ReleaseHardwareResources()
        {
            CancelVolumeScan();
            StopLive();

            _spectrometer?.Dispose();
            _spectrometer = null;

            _light?.Dispose();
            _light = null;
            _serialLight = null;

            _galvo?.Dispose();
            _galvo = null;

            _isInitialized = false;
        }

        public void Dispose()
        {
            ReleaseHardwareResources();
        }
    }
}