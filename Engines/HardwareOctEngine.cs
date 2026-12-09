using System;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using System.Xml.Linq;
using OctEngine_Ascan.Hardware;
using OctEngine_Ascan.Interfaces;
using OctEngine_Ascan.Models;

namespace OctEngine_Ascan.Engines
{
    /// <summary>
    /// Wasatch USB3 분광기 + NI-USB-6211(갈보/트리거) + LDPD 광원 통합 수집 및 DSP 엔진
    /// </summary>
    public class HardwareOctEngine : IOctAcquisitionEngine
    {
        public event EventHandler<AscanDataEventArgs> AscanReceived;

        private bool _isInitialized = false;
        private bool _isLive = false;
        private int _depthSize = 2048;
        private int _flybackSamples = 64;
        private CancellationTokenSource _cts;

        // DSP 연산용 사전 할당 버퍼 (GC 할당 방지)
        private float[] _hanningWindow;
        private float[] _backgroundSpectrum;
        private byte[] _processedAscanBuffer;

        // k-Space Resampling 보간용 캐시 테이블
        private int[] _resamplingMap;
        private double[] _resamplingFrac;

        // 하드웨어 컨트롤러
        private LdPdController _ldpd;
        private GalvoController _galvo;
        private SpectrometerController _spectrometer;

        public bool IsLive => _isLive;
        public bool IsGalvoReady => _galvo != null && _galvo.IsInitialized;

        public bool Initialize(int depthPoints = 2048)
        {
            _depthSize = depthPoints;
            _processedAscanBuffer = new byte[_depthSize];
            _backgroundSpectrum = new float[_depthSize];

            InitHanningWindow(_depthSize);

            try
            {
                // 1. Setup.xml 설정 로드
                string comPort = "COM4";
                int baudRate = 115200;
                int exposure = 5;
                int lineRate = 50000;
                string daqDevice = "Dev1";
                double galvoMaxVoltage = 5.0;

                LoadSetupXml(ref comPort, ref baudRate, ref exposure, ref lineRate, ref daqDevice, ref galvoMaxVoltage, ref _flybackSamples);

                // 2. 광원(SLD) 연결 (광원 포트 실패 시에도 스캐너/분광기 테스트는 가능하도록 경고만 출력)
                _ldpd = new LdPdController();
                if (_ldpd.Connect(comPort, baudRate))
                {
                    _ldpd.SetIntensity(50);
                    _ldpd.SetLaserOnOff(false); // 스캔 시작 전까지 레이저 대기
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

                // 4. USB 3.0 분광기 초기화
                _spectrometer = new SpectrometerController();
                _spectrometer.SimulationMode = _specSimMode;
                if (!_spectrometer.Initialize(_depthSize, exposure, lineRate))
                {
                    Console.WriteLine("[Error] USB 3.0 분광기 초기화 실패.");
                    return false;
                }
                InitKSpaceResamplingMap(_depthSize, _calibC0, _calibC1, _calibC2, _calibC3);
                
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
                _spectrometer.SetExternalTriggerMode(false); // 단발 캡처를 위해 내부 프리런 전환
                _spectrometer.StartAcquisition(1,0);
                Thread.Sleep(50);

                ushort[] rawSpectrum = new ushort[_depthSize];
                double[] accumSpectrum = new double[_depthSize];

                int validFrames = 0;
                for (int avg = 0; avg < numAverages; avg++)
                {
                    if (_spectrometer.FetchSingleLine(rawSpectrum))
                    {
                        for (int i = 0; i < _depthSize; i++) accumSpectrum[i] += rawSpectrum[i];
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
                    for (int i = 0; i < _depthSize; i++)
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

            // 1D Spot A-Scan 라이브 모드: 갈보를 (0,0)에 고정하고 프리런으로 실시간 신호 확인
            _galvo?.MoveToSpot(0, 0);
            _spectrometer.SetExternalTriggerMode(false);
            _spectrometer.StartAcquisition(1,0);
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
                _galvo.MoveToSpot(x, y); // NI-USB-6211 AO 즉시 전압 출력
            }
        }

        /// <summary>
        /// 3D 볼륨 수집: 분광기 외부 트리거 대기 -> 갈보/PFI4 동기 스캔 -> Flyback 제외 및 FFT 변환
        /// </summary>
        public async Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames)
        {
            if (!_isInitialized) throw new InvalidOperationException("Engine is not initialized.");
            if (_isLive) StopLive();

            int depth = _depthSize;
            int totalTriggerLinesPerFrame = xLines + _flybackSamples;
            byte[] volumeBuffer = new byte[xLines * yFrames * depth];

            return await Task.Run(() =>
            {
                // 프레임 수신용 버퍼 및 스레드 전용 DSP 작업 버퍼 할당
                ushort[][] rawFrameBuffer = new ushort[totalTriggerLinesPerFrame][];
                for (int i = 0; i < totalTriggerLinesPerFrame; i++)
                    rawFrameBuffer[i] = new ushort[depth];

                double[] workKSpec = new double[depth];
                double[] workReal = new double[depth];
                double[] workImag = new double[depth];
                byte[] lineAscan = new byte[depth];

                try
                {
                    // 1. 레이저 ON 및 분광기를 외부 트리거(NI-DAQ PFI4) 대기 상태로 먼저 오픈(Arming)
                    _ldpd?.SetLaserOnOff(true);
                    _spectrometer.SetExternalTriggerMode(true);
                    _spectrometer.StartAcquisition(linesPerFrame: totalTriggerLinesPerFrame, expectedFrames: yFrames);

                    // 2. NI-DAQ 갈보 파형 + 카운터 트리거 펄스 동시 출력 시작
                    _galvo.ExecuteVolumeScan(startX, endX, startY, pitchY, xLines, yFrames, _flybackSamples);

                    // 3. Y 프레임 단위로 수신하여 앞쪽 유효 xLines만 DSP 처리 (뒤쪽 Flyback 구간은 버림)
                    for (int y = 0; y < yFrames; y++)
                    {
                        bool ok = _spectrometer.FetchFrameLines(rawFrameBuffer, totalTriggerLinesPerFrame, timeoutMs: 2000);
                        if (!ok)
                        {
                            Console.WriteLine($"[Warning] Frame {y}/{yFrames} trigger acquisition timeout.");
                            break;
                        }

                        for (int x = 0; x < xLines; x++)
                        {
                            ProcessRawToAscan(rawFrameBuffer[x], lineAscan, workKSpec, workReal, workImag);
                            int dstOffset = ((y * xLines) + x) * depth;
                            Buffer.BlockCopy(lineAscan, 0, volumeBuffer, dstOffset, depth);
                        }
                    }

                    // 4. 하드웨어 파형 출력이 완전히 끝날 때까지 대기 후 종료
                    _galvo.WaitUntilDone(30000);
                }
                finally
                {
                    // 예외가 발생하더라도 반드시 갈보 정지 및 레이저 OFF 보장
                    _galvo?.Stop();
                    _spectrometer?.StopAcquisition();
                    _ldpd?.SetLaserOnOff(false);
                }

                return volumeBuffer;
            });
        }

        private async Task HardwareAcquisitionLoop(CancellationToken token)
        {
            ushort[] rawSpectrum = new ushort[_depthSize];
            double[] workKSpec = new double[_depthSize];
            double[] workReal = new double[_depthSize];
            double[] workImag = new double[_depthSize];

            while (!token.IsCancellationRequested && _isLive)
            {
                if (_spectrometer.FetchSingleLine(rawSpectrum))
                {
                    ProcessRawToAscan(rawSpectrum, _processedAscanBuffer, workKSpec, workReal, workImag);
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

        private void ProcessRawToAscan(ushort[] raw, byte[] outputAscan, double[] kSpec, double[] real, double[] imag)
        {
            int n = raw.Length;

            for (int i = 0; i < n; i++)
            {
                kSpec[i] = raw[i] - _backgroundSpectrum[i];
            }

            for (int i = 0; i < n; i++)
            {
                int idx = _resamplingMap[i];
                double frac = _resamplingFrac[i];

                double val1 = kSpec[idx];
                double val2 = (idx < n - 1) ? kSpec[idx + 1] : val1;

                real[i] = (val1 + frac * (val2 - val1)) * _hanningWindow[i];
                imag[i] = 0.0;
            }

            ComputeFFT(real, imag);

            int half = n / 2;
            for (int i = 0; i < half; i++)
            {
                double mag = Math.Sqrt(real[i] * real[i] + imag[i] * imag[i]);
                double logDb = 20.0 * Math.Log10(mag + 1e-6);
                byte intensity = (byte)Math.Min(255, Math.Max(0, logDb * 3.5));

                int outIdx = i * 2;
                if (outIdx < n) outputAscan[outIdx] = intensity;
                if (outIdx + 1 < n) outputAscan[outIdx + 1] = intensity;
            }
        }

        private void LoadSetupXml(ref string comPort, ref int baudRate, ref int exposure, ref int lineRate,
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
                    if (int.TryParse(camNode.Element("Exposure")?.Value, out int pExp)) exposure = pExp;
                    if (int.TryParse(camNode.Element("LineRate")?.Value, out int pLine)) lineRate = pLine;
                    if (bool.TryParse(camNode.Element("SimulationMode")?.Value, out bool pSim)) _specSimMode = pSim;

                    var inv = System.Globalization.CultureInfo.InvariantCulture;
                    if (double.TryParse(camNode.Element("C0")?.Value, System.Globalization.NumberStyles.Float, inv, out double c0)) _calibC0 = c0;
                    if (double.TryParse(camNode.Element("C1")?.Value, System.Globalization.NumberStyles.Float, inv, out double c1)) _calibC1 = c1;
                    if (double.TryParse(camNode.Element("C2")?.Value, System.Globalization.NumberStyles.Float, inv, out double c2)) _calibC2 = c2;
                    if (double.TryParse(camNode.Element("C3")?.Value, System.Globalization.NumberStyles.Float, inv, out double c3)) _calibC3 = c3;
                }

                var galvoNode = root.Element("Galvo");
                if (galvoNode != null)
                {
                    if (!string.IsNullOrWhiteSpace(galvoNode.Element("DeviceName")?.Value))
                        daqDevice = galvoNode.Element("DeviceName").Value.Trim();
                    if (double.TryParse(galvoNode.Element("MaxVoltage")?.Value, out double pVolt))
                        maxVoltage = pVolt;
                    if (int.TryParse(galvoNode.Element("FlybackSamples")?.Value, out int pFly))
                        flybackSamples = pFly;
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
                            new XElement("SimulationMode", true), // 실제 SDK 연동 후 false로 변경
                            new XElement("LineRate", 50000),
                            new XElement("Exposure", 5),
                            new XElement("C0", 800.0),
                            new XElement("C1", 0.03908158),
                            new XElement("C2", 0.0),
                            new XElement("C3", 0.0)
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

        private void InitHanningWindow(int size)
        {
            _hanningWindow = new float[size];
            for (int i = 0; i < size; i++)
                _hanningWindow[i] = (float)(0.5 * (1.0 - Math.Cos(2.0 * Math.PI * i / (size - 1))));
        }
        // HardwareOctEngine 클래스 멤버 필드 추가 (기본값: 800~880nm 선형 근사치, 입고 후 Setup.xml에서 성적서 값으로 교체)
        private bool _specSimMode = false;
        private double _calibC0 = 800.0;
        private double _calibC1 = 80.0 / 2047.0;
        private double _calibC2 = 0.0;
        private double _calibC3 = 0.0;

        private void InitKSpaceResamplingMap(int size, double c0, double c1, double c2, double c3)
        {
            _resamplingMap = new int[size];
            _resamplingFrac = new double[size];

            // 1. 픽셀별 실제 파장(nm) 및 파수 k(p) = 2*pi / lambda(p) 계산
            double[] kActual = new double[size];
            for (int p = 0; p < size; p++)
            {
                double lambda = c0 + p * (c1 + p * (c2 + p * c3));
                kActual[p] = 2.0 * Math.PI / Math.Max(1.0, lambda);
            }

            // 2. 등간격 k 그리드 생성 및 단조 구간 탐색(O(N))으로 보간 인덱스/비율 캐싱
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
                _resamplingFrac[i] = frac;
            }
        }
        private void ComputeFFT(double[] real, double[] imag)
        {
            int n = real.Length;
            int m = (int)(Math.Log(n) / Math.Log(2));

            for (int i = 0; i < n; i++)
            {
                int j = ReverseBits(i, m);
                if (j > i)
                {
                    double tr = real[i]; real[i] = real[j]; real[j] = tr;
                    double ti = imag[i]; imag[i] = imag[j]; imag[j] = ti;
                }
            }

            for (int len = 2; len <= n; len <<= 1)
            {
                double ang = -2.0 * Math.PI / len;
                double wlen_r = Math.Cos(ang);
                double wlen_i = Math.Sin(ang);

                for (int i = 0; i < n; i += len)
                {
                    double w_r = 1.0;
                    double w_i = 0.0;
                    int halfLen = len / 2;

                    for (int j = 0; j < halfLen; j++)
                    {
                        int u = i + j;
                        int v = u + halfLen;

                        double vr = real[v] * w_r - imag[v] * w_i;
                        double vi = real[v] * w_i + imag[v] * w_r;

                        real[v] = real[u] - vr;
                        imag[v] = imag[u] - vi;
                        real[u] += vr;
                        imag[u] += vi;

                        double next_r = w_r * wlen_r - w_i * wlen_i;
                        w_i = w_r * wlen_i + w_i * wlen_r;
                        w_r = next_r;
                    }
                }
            }
        }

        private int ReverseBits(int val, int bitCount)
        {
            int result = 0;
            for (int i = 0; i < bitCount; i++)
            {
                result = (result << 1) | (val & 1);
                val >>= 1;
            }
            return result;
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