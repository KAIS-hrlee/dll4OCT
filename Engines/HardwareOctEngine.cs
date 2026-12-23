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
        public event EventHandler<BscanDataEventArgs> LiveBscanReceived;
        public event Action<string> LogGenerated;

        private bool _isInitialized = false;
        private volatile bool _isLive = false;
        private volatile bool _isLiveBScan = false;
        private volatile bool _isVolumeScanning = false;

        private int _spectrumSize = 2048;
        private int _lineRateHz = 50000;
        private int _flybackSamples = 64;
        private int _maxDspThreads = 0;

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

        // Light 설정 파라미터
        private string _lightType = "Serial"; // Serial | NiAo | NiDio
        private string _lightDaqChannel = "Dev2/ao0";
        private double _lightMinVolts = 0.0;
        private double _lightMaxVolts = 5.0;
        private bool _lightInvertLogic = true;

        // Galvo 물리 캘리브레이션·타이밍 설정 파라미터
        private double _galvoVoltsPerMmX = 1.0;
        private double _galvoVoltsPerMmY = 1.0;
        private double _galvoOffsetVoltsX = 0.0;
        private double _galvoOffsetVoltsY = 0.0;
        private bool _galvoInvertX = false;
        private bool _galvoInvertY = false;
        private double _galvoDefaultFovXMm = 4.0;
        private double _galvoDefaultFovYMm = 4.0;
        private int _galvoImagingTailSamples = 20;
        private int _galvoServoLagSamples = 0;
        private int _galvoSettlingTimeMs = 200;
        private string _galvoTriggerTerminal = string.Empty;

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
        private double[] _baseDispersionPhase;
        private volatile Complex32[] _windowDispersionTable;
        private float[] _backgroundSpectrum;
        private byte[] _processedAscanBuffer;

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

        private SerialLdPdLightAdapter _serialLight;
        private IOctLightController _light;
        private GalvoController _galvo;
        private SpectrometerController _spectrometer;

        public string LastError { get; private set; } = string.Empty;

        public double DispersionA2 { get; private set; } = 0.0;
        public double DispersionA3 { get; private set; } = 0.0;

        public double MinDb { get; set; } = 66.0;
        public double MaxDb { get; set; } = 118.0;
        public int DcCutoffBins { get; set; } = 12;

        public bool EnableSpectralHighpass { get; set; } = true;
        public int HighpassHalfWindow { get; set; } = 64;

        /// <summary>공기 중 축 방향 촬영 깊이 (default.json: 2.6 mm)</summary>
        public double AxialRangeMm { get; set; } = 2.6;

        /// <summary>기본 기준 가로·세로 FOV 및 직전 스캔된 실제 물리 FOV (mm)</summary>
        public double DefaultFovXMm => _galvo != null ? _galvo.DefaultFovXMm : _galvoDefaultFovXMm;
        public double DefaultFovYMm => _galvo != null ? _galvo.DefaultFovYMm : _galvoDefaultFovYMm;
        public double LastScanFovXMm => _galvo != null ? _galvo.LastScanFovXMm : _galvoDefaultFovXMm;
        public double LastScanFovYMm => _galvo != null ? _galvo.LastScanFovYMm : _galvoDefaultFovYMm;

        public bool IsExternalRemapLoaded { get; private set; } = false;
        public string LoadedRemapPath { get; private set; } = string.Empty;

        public bool UseHalfDepthOutput { get; set; } = true;
        public int OutputDepthSize => UseHalfDepthOutput ? (_spectrumSize / 2) : _spectrumSize;
        public int EffectiveDspThreads => _maxDspThreads > 0 ? _maxDspThreads : Math.Max(1, Environment.ProcessorCount - 2);

        public bool IsNativeMklActive { get; private set; }
        public bool IsLive => _isLive;
        public bool IsLiveBScan => _isLiveBScan;
        public bool IsVolumeScanning => _isVolumeScanning;
        public bool IsGalvoReady => _galvo != null && _galvo.IsInitialized;
        public GalvoController Galvo => _galvo;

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

            IsNativeMklActive = Control.TryUseNativeMKL();
            Control.MaxDegreeOfParallelism = 1;
            Log($"[DSP] Native MKL Active: {IsNativeMklActive} (Provider: {FourierTransformControl.Provider}, Threads: {EffectiveDspThreads})");

            try
            {
                string comPort = "COM4";
                int baudRate = 115200;
                double exposure = 3.33;
                int lineRate = 50000;
                string daqDevice = "Dev1";
                double galvoMaxVoltage = 5.0;

                LoadSetupXml(ref comPort, ref baudRate, ref exposure, ref lineRate, ref daqDevice, ref galvoMaxVoltage, ref _flybackSamples);
                _lineRateHz = Math.Max(1000, lineRate);
                _processedAscanBuffer = new byte[OutputDepthSize];

                bool remapApplied = false;
                if (!string.IsNullOrWhiteSpace(_configuredRemapPath))
                {
                    remapApplied = LoadRemapFile(_configuredRemapPath, _invertRemapPhase);
                }

                if (!remapApplied)
                {
                    ResetToPolynomialCalibration();
                }

                // 광원 / 광감쇠기 초기화 (Serial | NiAo | NiDio)
                InitializeConfiguredLight(comPort, baudRate);

                // NI-USB-6211 갈보 및 트리거 초기화 (물리 스케일 및 서보 지연·안정화 파라미터 주입)
                _galvo = new GalvoController
                {
                    VoltsPerMmX = _galvoVoltsPerMmX,
                    VoltsPerMmY = _galvoVoltsPerMmY,
                    OffsetVoltsX = _galvoOffsetVoltsX,
                    OffsetVoltsY = _galvoOffsetVoltsY,
                    InvertAxisX = _galvoInvertX,
                    InvertAxisY = _galvoInvertY,
                    DefaultFovXMm = _galvoDefaultFovXMm,
                    DefaultFovYMm = _galvoDefaultFovYMm,
                    ImagingTailSamples = _galvoImagingTailSamples,
                    ServoLagSamples = _galvoServoLagSamples,
                    SettlingTimeMs = _galvoSettlingTimeMs,
                    TriggerOutputTerminal = _galvoTriggerTerminal
                };
                _galvo.LogGenerated += msg => Log(msg);

                if (!_galvo.Initialize(daqDevice, galvoMaxVoltage, _lineRateHz))
                {
                    LastError = $"NI-DAQ Galvo({daqDevice}) 초기화 실패 (NI MAX 디바이스명을 확인하세요).";
                    Log($"[Error] {LastError}");
                    return false;
                }

                // USB 3.0 분광기 초기화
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

        private void InitializeConfiguredLight(string comPort, int baudRate)
        {
            if (string.Equals(_lightType, "NiAo", StringComparison.OrdinalIgnoreCase) ||
                string.Equals(_lightType, "NiDio", StringComparison.OrdinalIgnoreCase))
            {
                var mode = string.Equals(_lightType, "NiAo", StringComparison.OrdinalIgnoreCase)
                    ? NiLightControlMode.AnalogAttenuator
                    : NiLightControlMode.DigitalShutter;

                var niLight = new NiDaqLightController(mode, _lightDaqChannel, _lightMinVolts, _lightMaxVolts, _lightInvertLogic);
                niLight.LogGenerated += msg => Log(msg);
                _light = niLight;

                if (niLight.Initialize())
                {
                    _light.SetIntensity(50);
                    _light.SetEmission(false);
                }
                else
                {
                    Log($"[Warning] NI-DAQ Light/Attenuator({_lightDaqChannel}) 초기화 실패.");
                }
                return;
            }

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
        }

        public void SetCustomLightController(IOctLightController customController)
        {
            if (customController == null) return;
            _light?.Dispose();
            _light = customController;
            Log($"[Light] Custom Light Controller attached: {customController.GetType().Name}");
        }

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
                _galvo?.MoveToSpotMm(0.0, 0.0);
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

        public void StartLive()
        {
            if (!_isInitialized || _isVolumeScanning) return;
            if (_isLive) StopLive();

            _galvo?.MoveToSpotMm(0.0, 0.0);
            _spectrometer.SetExternalTriggerMode(false);
            _spectrometer.StartAcquisition(1, 0);
            _light?.SetEmission(true);

            _isLive = true;
            _isLiveBScan = false;
            _liveCts = new CancellationTokenSource();
            CancellationToken token = _liveCts.Token;
            Task.Run(() => SpotLiveAcquisitionLoop(token), token);
        }

        public void StartLiveBScan(short startX = -16000, short endX = 16000, short fixedY = 0, int xLines = 512)
        {
            if (!_isInitialized || _isVolumeScanning) return;
            if (_isLive) StopLive();

            xLines = Math.Max(64, Math.Min(2048, xLines));
            int totalTriggerLines = _galvo.GetTotalSamplesPerFrame(xLines, _flybackSamples);

            _light?.SetEmission(true);
            _spectrometer.SetExternalTriggerMode(true);
            _spectrometer.StartAcquisition(linesPerFrame: totalTriggerLines, expectedFrames: 0);
            _galvo.StartContinuousBScan(startX, endX, fixedY, xLines, _flybackSamples);

            _isLive = true;
            _isLiveBScan = true;
            _liveCts = new CancellationTokenSource();
            CancellationToken token = _liveCts.Token;
            Task.Run(() => LiveBscanAcquisitionLoop(xLines, totalTriggerLines, token), token);

            Log($"[LIVE B-SCAN] 연속 단면 스트리밍 시작 (FOV X:{_galvo.LastScanFovXMm:F2}mm, Lines:{xLines}, Triggers/Frame:{totalTriggerLines})");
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

        public void MoveGalvoToMm(double xMm, double yMm)
        {
            if (_galvo != null && _galvo.IsInitialized)
            {
                _galvo.MoveToSpotMm(xMm, yMm);
            }
        }

        public Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames)
        {
            return AcquireVolumeDataAsync(startX, endX, startY, pitchY, xLines, yFrames, CancellationToken.None);
        }

        public Task<byte[]> AcquireVolumeDataAsync(
            short startX, short endX, short startY, short pitchY,
            int xLines, int yFrames, CancellationToken cancellationToken)
        {
            return RunVolumeAcquisitionCoreAsync(
                () => _galvo.ExecuteVolumeScan(startX, endX, startY, pitchY, xLines, yFrames, _flybackSamples),
                xLines, yFrames, cancellationToken);
        }

        /// <summary>
        /// 물리 치수(mm) 직접 지정 3D 볼륨 수집 (보조 카메라 호모그래피 ROI 연동용)
        /// </summary>
        public Task<byte[]> AcquireVolumeByMmAsync(
            double startXMm, double endXMm, double startYMm, double endYMm,
            int xLines, int yFrames, CancellationToken cancellationToken = default(CancellationToken))
        {
            return RunVolumeAcquisitionCoreAsync(
                () => _galvo.ExecuteVolumeScanMm(startXMm, endXMm, startYMm, endYMm, xLines, yFrames, _flybackSamples),
                xLines, yFrames, cancellationToken);
        }

        private async Task<byte[]> RunVolumeAcquisitionCoreAsync(
            Action startGalvoAction, int xLines, int yFrames, CancellationToken cancellationToken)
        {
            if (!_isInitialized) throw new InvalidOperationException("Engine is not initialized.");
            if (_isLive) StopLive();

            int specSize = _spectrumSize;
            int outDepth = OutputDepthSize;
            int bscanBytes = xLines * outDepth;

            // GalvoController의 선형 연장(ImagingTailSamples) + Flyback을 포함한 정확한 프레임당 트리거 수 동기화
            int totalTriggerLinesPerFrame = _galvo.GetTotalSamplesPerFrame(xLines, _flybackSamples);
            int servoLag = _galvo.EffectiveServoLagSamples;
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

                        // 2. 갈보 시작점 선행 이동 + Settling 대기 후 PFI 트리거 클럭 동시 출력
                        startGalvoAction();

                        // 3. Y 프레임 루프 (서보 지연 오프셋 servoLag 만큼 시프트하여 유효 xLines 추출)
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
                                ProcessRawToAscan(rawFrameBuffer[servoLag + x], volumeBuffer, lineDstOffset, work);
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

                        // 스캔 종료 후 미러를 부드럽게 원점(0mm, 0mm)으로 파킹
                        try { _galvo?.MoveToSpotMm(0.0, 0.0); } catch { }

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

                Log($"[DSP Benchmark] Volume {xLines}x{processedFrames}x{outDepth} ({LastScanFovXMm:F2}x{LastScanFovYMm:F2}x{AxialRangeMm:F2}mm) | " +
                    $"Total: {totalSw.ElapsedMilliseconds}ms | Pure DSP: {dspSw.ElapsedMilliseconds}ms ({dspRateKhz:F1} kHz, MKL:{IsNativeMklActive})");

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

                    int servoLag = _galvo.EffectiveServoLagSamples;

                    Parallel.For(0, xLines, parallelOpts, x =>
                    {
                        DspThreadBuffer work = threadLocalBuf.Value;
                        ProcessRawToAscan(rawFrameBuffer[servoLag + x], workingBscan, x * outDepth, work);
                    });

                    var liveHandler = LiveBscanReceived;
                    if (liveHandler != null)
                    {
                        byte[] frameCopy = new byte[bscanBytes];
                        Buffer.BlockCopy(workingBscan, 0, frameCopy, 0, bscanBytes);
                        liveHandler.Invoke(this, new BscanDataEventArgs(frameIdx, 0, xLines, outDepth, frameCopy));
                    }

                    if (AscanReceived != null && ascanThrottleSw.ElapsedMilliseconds >= 33)
                    {
                        Buffer.BlockCopy(workingBscan, centerX * outDepth, centerAscan, 0, outDepth);
                        AscanReceived.Invoke(this, new AscanDataEventArgs(centerAscan, rawFrameBuffer[servoLag + centerX]));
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
                if (!string.Equals(_lightType, "Serial", StringComparison.OrdinalIgnoreCase))
                    return _light != null && _light.IsConnected;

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
            if (!string.Equals(_lightType, "Serial", StringComparison.OrdinalIgnoreCase))
            {
                bool ok = _light != null && _light.IsConnected;
                detailLog = ok ? $"NI-DAQ Light Mode ({_lightType}: {_lightDaqChannel})" : $"NI-DAQ Light Disconnected ({_lightDaqChannel})";
                return ok;
            }

            if (_serialLight == null)
            {
                _serialLight = new SerialLdPdLightAdapter();
                _light = _serialLight;
            }
            return _serialLight.Connect(portName, baudRate, out detailLog);
        }

        public void SetLaserIntensity(int percent) => _light?.SetIntensity(percent);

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

            prefix[0] = 0f;
            float runningSum = 0f;
            for (int i = 0; i < n; i++)
            {
                float v = raw[i] - bg[i];
                kSpec[i] = v;
                runningSum += v;
                prefix[i + 1] = runningSum;
            }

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

            Fourier.Forward(fftBuffer, FourierOptions.NoScaling);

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
                    string lType = lightNode.Element("Type")?.Value?.Trim();
                    if (!string.IsNullOrEmpty(lType)) _lightType = lType;

                    var portElem = lightNode.Element("Port") ?? lightNode.Element("ComPort");
                    if (!string.IsNullOrWhiteSpace(portElem?.Value)) comPort = portElem.Value.Trim();
                    if (int.TryParse(lightNode.Element("BaudRate")?.Value, out int pBaud)) baudRate = pBaud;

                    string lChan = lightNode.Element("DaqChannel")?.Value?.Trim();
                    if (!string.IsNullOrEmpty(lChan)) _lightDaqChannel = lChan;
                    if (double.TryParse(lightNode.Element("MinVolts")?.Value, NumberStyles.Float, inv, out double minV)) _lightMinVolts = minV;
                    if (double.TryParse(lightNode.Element("MaxVolts")?.Value, NumberStyles.Float, inv, out double maxV)) _lightMaxVolts = maxV;
                    if (bool.TryParse(lightNode.Element("InvertLogic")?.Value, out bool invL)) _lightInvertLogic = invL;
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

                    if (double.TryParse(galvoNode.Element("VoltsPerMmX")?.Value, NumberStyles.Float, inv, out double vpmX) && vpmX > 0.05)
                        _galvoVoltsPerMmX = vpmX;
                    if (double.TryParse(galvoNode.Element("VoltsPerMmY")?.Value, NumberStyles.Float, inv, out double vpmY) && vpmY > 0.05)
                        _galvoVoltsPerMmY = vpmY;
                    if (double.TryParse(galvoNode.Element("OffsetVoltsX")?.Value, NumberStyles.Float, inv, out double offX))
                        _galvoOffsetVoltsX = offX;
                    if (double.TryParse(galvoNode.Element("OffsetVoltsY")?.Value, NumberStyles.Float, inv, out double offY))
                        _galvoOffsetVoltsY = offY;
                    if (bool.TryParse(galvoNode.Element("InvertX")?.Value, out bool invX))
                        _galvoInvertX = invX;
                    if (bool.TryParse(galvoNode.Element("InvertY")?.Value, out bool invY))
                        _galvoInvertY = invY;

                    if (double.TryParse(galvoNode.Element("FovXMm")?.Value, NumberStyles.Float, inv, out double fovX) && fovX > 0.1)
                        _galvoDefaultFovXMm = fovX;
                    if (double.TryParse(galvoNode.Element("FovYMm")?.Value, NumberStyles.Float, inv, out double fovY) && fovY > 0.1)
                        _galvoDefaultFovYMm = fovY;

                    if (int.TryParse(galvoNode.Element("ImagingTailSamples")?.Value, out int tailS))
                        _galvoImagingTailSamples = Math.Max(0, tailS);
                    if (int.TryParse(galvoNode.Element("ServoLagSamples")?.Value, out int lagS))
                        _galvoServoLagSamples = Math.Max(0, lagS);
                    if (int.TryParse(galvoNode.Element("SettlingTimeMs")?.Value, out int setMs))
                        _galvoSettlingTimeMs = Math.Max(0, setMs);

                    string trigTerm = galvoNode.Element("TriggerTerminal")?.Value?.Trim();
                    if (trigTerm != null) _galvoTriggerTerminal = trigTerm;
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
                            new XElement("Type", "Serial"),
                            new XElement("Port", "COM4"),
                            new XElement("BaudRate", "115200"),
                            new XElement("DaqChannel", "Dev2/ao0"),
                            new XElement("MinVolts", 0.0),
                            new XElement("MaxVolts", 5.0),
                            new XElement("InvertLogic", true)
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
                            new XElement("VoltsPerMmX", 1.0),
                            new XElement("VoltsPerMmY", 1.0),
                            new XElement("OffsetVoltsX", 0.0),
                            new XElement("OffsetVoltsY", 0.0),
                            new XElement("InvertX", false),
                            new XElement("InvertY", false),
                            new XElement("FovXMm", 4.0),
                            new XElement("FovYMm", 4.0),
                            new XElement("FlybackSamples", 64),
                            new XElement("ImagingTailSamples", 20),
                            new XElement("ServoLagSamples", 0),
                            new XElement("SettlingTimeMs", 200),
                            new XElement("TriggerTerminal", "")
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
                double u = (i - half) / half;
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