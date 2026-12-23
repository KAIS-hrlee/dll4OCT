using System;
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

namespace OctEngine_Ascan.Engines
{
    /// <summary>
    /// Wasatch USB3 분광기 + NI-USB-6211(갈보/트리거) + Intel MKL 병렬 DSP 엔진
    /// </summary>
    public class HardwareOctEngine : IOctAcquisitionEngine
    {
        public event EventHandler<AscanDataEventArgs> AscanReceived;
        public event EventHandler<BscanDataEventArgs> BscanReceived;

        private bool _isInitialized = false;
        private bool _isLive = false;
        private int _spectrumSize = 2048; // 분광기 원본 픽셀 수
        private int _flybackSamples = 64;
        private CancellationTokenSource _cts;

        // Setup.xml 연동 파라미터 (SDK 실장 전 기본값: SimulationMode = true)
        private bool _specSimMode = true;
        private double _calibC0 = 800.0;
        private double _calibC1 = 80.0 / 2047.0;
        private double _calibC2 = 0.0;
        private double _calibC3 = 0.0;

        // DSP 연산용 사전 할당 버퍼 (단정밀도 float 통일로 메모리 대역폭 절약)
        private Complex32[] _windowDispersionTable;
        private float[] _backgroundSpectrum;
        private byte[] _processedAscanBuffer;

        /// <summary>2차·3차 수치 분산 보상 계수 (정규화 파수 u in [-1, 1] 기준 rad, 일반 튜닝 범위: -30.0 ~ +30.0)</summary>
        public double DispersionA2 { get; private set; } = 0.0;
        public double DispersionA3 { get; private set; } = 0.0;

        /// <summary>로그 스케일 다이나믹 레인지 윈도우 (MinDb 이하 노이즈는 0 블랙아웃, MaxDb 이상은 255 클리핑)</summary>
        public double MinDb { get; set; } = 66.0;
        public double MaxDb { get; set; } = 118.0;

        /// <summary>FFT 직후 z=0 최상단 잔류 DC 자기상관 아티팩트를 제거할 픽셀 수</summary>
        public int DcCutoffBins { get; set; } = 6;

        // k-Space Resampling 보간용 캐시 테이블
        private int[] _resamplingMap;
        private float[] _resamplingFrac;

        // 하드웨어 컨트롤러
        private LdPdController _ldpd;
        private GalvoController _galvo;
        private SpectrometerController _spectrometer;
        public string LastError { get; private set; } = string.Empty;
        public event Action<string> LogGenerated;

        /// <summary>
        /// true(권장): FFT 유효 깊이(1024 byte)만 출력하여 볼륨 메모리/렌더링 부하 50% 절감
        /// false: 레거시 뷰어 호환용 2배 중복 복사(2048 byte) 출력
        /// </summary>
        public bool UseHalfDepthOutput { get; set; } = true;

        /// <summary>
        /// 상위 3DRender.cs 및 UI 차트에 전달할 실제 A-Scan 출력 깊이 바이트 길이 (기본 1024)
        /// </summary>
        public int OutputDepthSize => UseHalfDepthOutput ? (_spectrumSize / 2) : _spectrumSize;

        public bool IsNativeMklActive { get; private set; }
        public bool IsLive => _isLive;
        public bool IsGalvoReady => _galvo != null && _galvo.IsInitialized;

        // Parallel.For 스레드별 무할당 작업 버퍼
        private sealed class DspThreadBuffer
        {
            public readonly float[] KSpec;
            public readonly Complex32[] FftBuffer;

            public DspThreadBuffer(int spectrumSize)
            {
                KSpec = new float[spectrumSize];
                FftBuffer = new Complex32[spectrumSize];
            }
        }

        public bool Initialize(int depthPoints = 2048)
        {
            _spectrumSize = depthPoints;
            _backgroundSpectrum = new float[_spectrumSize];
            _processedAscanBuffer = new byte[OutputDepthSize];

            // 0. Intel MKL 네이티브 FFT 활성화
            // 개별 2048-pt FFT 내부의 OpenMP 스레드 분할을 막고(1), B-Scan 라인 단위로 C# Parallel.For 병렬화
            IsNativeMklActive = Control.TryUseNativeMKL();
            Control.MaxDegreeOfParallelism = 1;
            Console.WriteLine($"[DSP] Native MKL Active: {IsNativeMklActive} (Provider: {FourierTransformControl.Provider})");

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
                RebuildWindowDispersionTable(_spectrumSize, DispersionA2, DispersionA3);

                // XML에서 읽은 UseHalfDepthOutput 기준 출력 버퍼 크기 재확인
                _processedAscanBuffer = new byte[OutputDepthSize];

                // 성적서 다항식 계수(C0~C3) 기반 k-Space 보간 테이블 생성
                InitKSpaceResamplingMap(_spectrumSize, _calibC0, _calibC1, _calibC2, _calibC3);

                // 2. 광원(SLD) 연결
                _ldpd = new LdPdController();
                if (_ldpd.Connect(comPort, baudRate))
                {
                    _ldpd.SetIntensity(50);
                    _ldpd.SetLaserOnOff(false);
                }
                else
                {
                    Console.WriteLine($"[Warning] LDPD Laser Port({comPort}) Connect Failed.");
                }

                // 3. NI-USB-6211 갈보 및 트리거 초기화
                _galvo = new GalvoController();
                if (!_galvo.Initialize(daqDevice, galvoMaxVoltage, lineRate))
                {
                    Console.WriteLine($"[Error] NI-DAQ Galvo({daqDevice}) 초기화 실패.");
                    return false;
                }

                // 4. USB 3.0 분광기 초기화 (Initialize 호출 전에 SimulationMode 먼저 반영)
                _spectrometer = new SpectrometerController { SimulationMode = _specSimMode };
                _spectrometer.LogGenerated += msg => LogGenerated?.Invoke(msg);

                if (!_spectrometer.Initialize(_spectrumSize, exposure, lineRate))
                {
                    LastError = _spectrometer.LastError;
                    LogGenerated?.Invoke($"[Error] 분광기 초기화 실패: {LastError}");
                    return false;
                }

                _isInitialized = true;
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"Hardware Initialization Failed: {ex.Message}");
                _isInitialized = false;
                return false;
            }
        }

        public bool CaptureBackground(int numAverages = 16)
        {
            if (!_isInitialized) return false;

            try
            {
                _ldpd?.SetLaserOnOff(true);
                _galvo?.MoveToSpot(0, 0);
                _spectrometer.SetExternalTriggerMode(false);
                _spectrometer.StartAcquisition(1, 0);
                Thread.Sleep(50);

                ushort[] rawSpectrum = new ushort[_spectrumSize];
                double[] accumSpectrum = new double[_spectrumSize];

                int validFrames = 0;
                for (int avg = 0; avg < numAverages; avg++)
                {
                    if (_spectrometer.FetchSingleLine(rawSpectrum))
                    {
                        for (int i = 0; i < _spectrumSize; i++) accumSpectrum[i] += rawSpectrum[i];
                        validFrames++;
                    }
                    Thread.Sleep(5);
                }

                if (!_isLive)
                {
                    _spectrometer.StopAcquisition();
                    _ldpd?.SetLaserOnOff(false);
                }

                if (validFrames > 0)
                {
                    for (int i = 0; i < _spectrumSize; i++)
                        _backgroundSpectrum[i] = (float)(accumSpectrum[i] / validFrames);
                    return true;
                }
                return false;
            }
            catch
            {
                return false;
            }
        }

        public void StartLive()
        {
            if (!_isInitialized || _isLive) return;

            _galvo?.MoveToSpot(0, 0);
            _spectrometer.SetExternalTriggerMode(false);
            _spectrometer.StartAcquisition(1, 0);
            _ldpd?.SetLaserOnOff(true);

            _isLive = true;
            _cts = new CancellationTokenSource();
            Task.Run(() => HardwareAcquisitionLoop(_cts.Token), _cts.Token);
        }

        public void StopLive()
        {
            if (!_isLive) return;

            _isLive = false;
            _cts?.Cancel();

            _spectrometer?.StopAcquisition();
            _ldpd?.SetLaserOnOff(false);
            _galvo?.Stop();
        }

        public void MoveGalvoTo(short x, short y)
        {
            if (_galvo != null && _galvo.IsInitialized)
            {
                _galvo.MoveToSpot(x, y);
            }
        }

        /// <summary>
        /// 3D 볼륨 수집 및 멀티코어 MKL 병렬 변환 (벤치마크 로그 및 실시간 B-Scan 이벤트 포함)
        /// </summary>
        public async Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames)
        {
            if (!_isInitialized) throw new InvalidOperationException("Engine is not initialized.");
            if (_isLive) StopLive();

            int specSize = _spectrumSize;
            int outDepth = OutputDepthSize;
            int bscanBytes = xLines * outDepth;
            int totalTriggerLinesPerFrame = xLines + _flybackSamples;
            byte[] volumeBuffer = new byte[bscanBytes * yFrames];

            return await Task.Run(() =>
            {
                ushort[][] rawFrameBuffer = new ushort[totalTriggerLinesPerFrame][];
                for (int i = 0; i < totalTriggerLinesPerFrame; i++)
                    rawFrameBuffer[i] = new ushort[specSize];

                var totalSw = Stopwatch.StartNew();
                var dspSw = new Stopwatch();
                int processedFrames = 0;

                // 스레드별 전용 DSP 버퍼 (볼륨 스캔 1회 동안 GC 할당 0회)
                using (var threadLocalBuf = new ThreadLocal<DspThreadBuffer>(() => new DspThreadBuffer(specSize)))
                {
                    try
                    {
                        // 1. 레이저 ON 및 분광기 외부 트리거 대기(Arming)
                        _ldpd?.SetLaserOnOff(true);
                        _spectrometer.SetExternalTriggerMode(true);
                        _spectrometer.StartAcquisition(linesPerFrame: totalTriggerLinesPerFrame, expectedFrames: yFrames);

                        // 2. NI-DAQ 갈보 파형 + PFI4 트리거 동시 시작
                        _galvo.ExecuteVolumeScan(startX, endX, startY, pitchY, xLines, yFrames, _flybackSamples);

                        // 3. Y 프레임 루프: 수신 직후 유효 xLines를 멀티코어 병렬 FFT로 volumeBuffer에 직접 기록
                        for (int y = 0; y < yFrames; y++)
                        {
                            bool ok = _spectrometer.FetchFrameLines(rawFrameBuffer, totalTriggerLinesPerFrame, timeoutMs: 2000);
                            if (!ok)
                            {
                                Console.WriteLine($"[Warning] Frame {y}/{yFrames} trigger acquisition timeout.");
                                break;
                            }

                            dspSw.Start();
                            int frameBaseOffset = y * bscanBytes;

                            Parallel.For(0, xLines, x =>
                            {
                                DspThreadBuffer work = threadLocalBuf.Value;
                                int lineDstOffset = frameBaseOffset + (x * outDepth);
                                ProcessRawToAscan(rawFrameBuffer[x], volumeBuffer, lineDstOffset, work.KSpec, work.FftBuffer);
                            });
                            dspSw.Stop();
                            processedFrames++;

                            // 실시간 2D 단면 뷰어 구독자가 있을 때만 현재 B-Scan 슬라이스 전달
                            var bscanHandler = BscanReceived;
                            if (bscanHandler != null)
                            {
                                byte[] bscanSlice = new byte[bscanBytes];
                                Buffer.BlockCopy(volumeBuffer, frameBaseOffset, bscanSlice, 0, bscanBytes);
                                bscanHandler.Invoke(this, new BscanDataEventArgs(y, yFrames, xLines, outDepth, bscanSlice));
                            }
                        }

                        // 4. 갈보 파형 출력 완료 대기
                        _galvo.WaitUntilDone(30000);
                    }
                    finally
                    {
                        _galvo?.Stop();
                        _spectrometer?.StopAcquisition();
                        _ldpd?.SetLaserOnOff(false);
                    }
                }

                totalSw.Stop();
                int totalAscans = processedFrames * xLines;
                double dspSec = Math.Max(1e-6, dspSw.Elapsed.TotalSeconds);
                double dspRateKhz = (totalAscans / dspSec) / 1000.0;

                Console.WriteLine(
                    $"[DSP Benchmark] Volume {xLines}x{processedFrames}x{outDepth} ({volumeBuffer.Length / (1024 * 1024)}MB) | " +
                    $"Total: {totalSw.ElapsedMilliseconds}ms | Pure DSP: {dspSw.ElapsedMilliseconds}ms ({dspRateKhz:F1} kHz, MKL:{IsNativeMklActive})");

                return volumeBuffer;
            });
        }

        private async Task HardwareAcquisitionLoop(CancellationToken token)
        {
            ushort[] rawSpectrum = new ushort[_spectrumSize];
            var work = new DspThreadBuffer(_spectrumSize);

            while (!token.IsCancellationRequested && _isLive)
            {
                if (_spectrometer.FetchSingleLine(rawSpectrum))
                {
                    if (_processedAscanBuffer.Length != OutputDepthSize)
                        _processedAscanBuffer = new byte[OutputDepthSize];

                    ProcessRawToAscan(rawSpectrum, _processedAscanBuffer, 0, work.KSpec, work.FftBuffer);
                    AscanReceived?.Invoke(this, new AscanDataEventArgs(_processedAscanBuffer, rawSpectrum));
                }

                await Task.Delay(16, token).ConfigureAwait(false);
            }
        }

        public bool ReconnectLaser(string portName, int baudRate = 115200)
        {
            try
            {
                _ldpd?.Disconnect();
                _ldpd = new LdPdController();
                return _ldpd.Connect(portName, baudRate);
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[HardwareOctEngine] Laser reconnect failed: {ex.Message}");
                return false;
            }
        }

        public bool ReconnectLaser(string portName, int baudRate, out string detailLog)
        {
            if (_ldpd == null) _ldpd = new LdPdController();
            return _ldpd.Connect(portName, baudRate, out detailLog);
        }

        public void SetLaserIntensity(int percent) => _ldpd?.SetIntensity(percent);

        // 4) ProcessRawToAscan() 전체 교체
        private void ProcessRawToAscan(ushort[] raw, byte[] dstBuffer, int dstOffset, float[] kSpec, Complex32[] fftBuffer)
        {
            int n = _spectrumSize;
            Complex32[] wdTable = _windowDispersionTable;

            // 1. Background 스펙트럼 차감
            for (int i = 0; i < n; i++)
            {
                kSpec[i] = raw[i] - _backgroundSpectrum[i];
            }

            // 2. 등간격 파수(k) 선형 보간 + Hanning Window + 수치 분산 보상 복소 위상 동시 적용
            for (int i = 0; i < n; i++)
            {
                int idx = _resamplingMap[i];
                float frac = _resamplingFrac[i];

                float val1 = kSpec[idx];
                float val2 = (idx < n - 1) ? kSpec[idx + 1] : val1;
                float sample = val1 + frac * (val2 - val1);

                Complex32 wd = wdTable[i];
                fftBuffer[i] = new Complex32(sample * wd.Real, sample * wd.Imaginary);
            }

            // 3. 고속 Forward FFT
            Fourier.Forward(fftBuffer, FourierOptions.NoScaling);

            // 4. 상단 DC 아티팩트 마스킹 및 [MinDb ~ MaxDb] 다이나믹 레인지 윈도윙 -> 8-bit 변환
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
                    if (double.TryParse(camNode.Element("Exposure")?.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double pExp)) exposure = pExp;
                    if (int.TryParse(camNode.Element("LineRate")?.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out int pLine)) lineRate = pLine;
                    if (bool.TryParse(camNode.Element("SimulationMode")?.Value, out bool pSim)) _specSimMode = pSim;
                    if (bool.TryParse(camNode.Element("HalfDepthOutput")?.Value, out bool pHalf)) UseHalfDepthOutput = pHalf;

                    var inv = CultureInfo.InvariantCulture;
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
                    if (double.TryParse(galvoNode.Element("MaxVoltage")?.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double pVolt))
                        maxVoltage = pVolt;
                    if (int.TryParse(galvoNode.Element("FlybackSamples")?.Value, out int pFly))
                        flybackSamples = pFly;
                }

                var dspNode = root.Element("Dsp");
                if (dspNode != null)
                {
                    var inv = CultureInfo.InvariantCulture;
                    if (double.TryParse(dspNode.Element("MinDb")?.Value, NumberStyles.Float, inv, out double minD)) MinDb = minD;
                    if (double.TryParse(dspNode.Element("MaxDb")?.Value, NumberStyles.Float, inv, out double maxD)) MaxDb = maxD;
                    if (double.TryParse(dspNode.Element("DispersionA2")?.Value, NumberStyles.Float, inv, out double a2)) DispersionA2 = a2;
                    if (double.TryParse(dspNode.Element("DispersionA3")?.Value, NumberStyles.Float, inv, out double a3)) DispersionA3 = a3;
                    if (int.TryParse(dspNode.Element("DcCutoffBins")?.Value, out int dcBins)) DcCutoffBins = dcBins;
                }
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Config Error] Setup.xml loading failed: {ex.Message}");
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
                            new XElement("DcCutoffBins", 6)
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
        // 3) 실시간 UI 슬라이더 연동용 메서드 및 사전 캐싱 테이블 빌더 (기존 InitHanningWindow 대체)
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

            for (int i = 0; i < size; i++)
            {
                double w = 0.5 * (1.0 - Math.Cos(2.0 * Math.PI * i / (size - 1)));
                double u = (i - half) / half; // [-1.0, +1.0] 정규화 파수
                double phase = (a2 * u * u) + (a3 * u * u * u);

                table[i] = new Complex32(
                    (float)(w * Math.Cos(phase)),
                    (float)(w * Math.Sin(phase)));
            }

            // 스레드 안전 원자적 참조 교체 (50kHz 스트리밍 중 락 없이 즉시 반영)
            _windowDispersionTable = table;
        }

        private void InitKSpaceResamplingMap(int size, double c0, double c1, double c2, double c3)
        {
            _resamplingMap = new int[size];
            _resamplingFrac = new float[size];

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

                _resamplingMap[i] = cursor;
                _resamplingFrac[i] = (float)frac;
            }
        }

        public void Dispose()
        {
            StopLive();
            _spectrometer?.Dispose();
            _ldpd?.Disconnect();
            _galvo?.Dispose();
            _cts?.Dispose();
        }
    }
}