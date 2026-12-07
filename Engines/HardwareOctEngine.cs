using System;
using System.IO;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Xml.Linq;
using OctEngine_Ascan.Hardware;
using OctEngine_Ascan.Interfaces;
using OctEngine_Ascan.Models;

namespace OctEngine_Ascan.Engines
{
    /// <summary>
    /// 실제 Euresys Frame Grabber 및 OCT 분광기 카메라와 연동되는 Hardware A-Scan 수집 및 DSP 엔진
    /// (외부 Setup.xml 로딩 및 Galvo/LDPD/Grabber 통합 제어)
    /// </summary>
    public class HardwareOctEngine : IOctAcquisitionEngine
    {
        public event EventHandler<AscanDataEventArgs> AscanReceived;

        private bool _isInitialized = false;
        private bool _isLive = false;
        private int _depthSize = 2048;
        private CancellationTokenSource _cts;

        // Euresys MultiCam 채널 핸들
        private uint _channelHandle = 0;

        // DSP 연산용 버퍼 및 Look-Up Table
        private float[] _hanningWindow;
        private float[] _backgroundSpectrum;
        private byte[] _processedAscanBuffer;
        private double[] _kResampledSpectrum;

        // k-Space Resampling 보간용 캐시 테이블
        private int[] _resamplingMap;
        private double[] _resamplingFrac;

        public bool IsLive => _isLive;
        public bool IsGalvoReady => _galvo != null && _galvo.IsInitialized;

        #region Native Euresys MultiCam P/Invoke
        private const string MULTICAM_DLL = "MultiCam.dll";

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McOpenDriver(string driverName);

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McCreateChannel(string connector, out uint channelHandle);

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McSetParamInt(uint handle, string paramName, int value);

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McSetParamString(uint handle, string paramName, string value);

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McGetParamPtr(uint handle, string paramName, out IntPtr ptr);

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McCloseDriver();
        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McGetParamInt(uint handle, string paramName, out int value);

        [DllImport(MULTICAM_DLL, CallingConvention = CallingConvention.Cdecl)]
        private static extern int McGetParamStr(uint handle, string paramName, StringBuilder value, uint maxLength);
        #endregion

        // 하드웨어 컨트롤러
        private LdPdController _ldpd;
        private GalvoController _galvo;

        /// <summary>
        /// 하드웨어, 외부 XML 설정, k-space LUT 및 DSP 버퍼 초기화
        /// </summary>
        public bool Initialize(int depthPoints = 2048)
        {
            _depthSize = depthPoints;
            _processedAscanBuffer = new byte[_depthSize];
            _backgroundSpectrum = new float[_depthSize];
            _kResampledSpectrum = new double[_depthSize];

            InitHanningWindow(_depthSize);
            InitKSpaceResamplingMap(_depthSize);

            try
            {
                // 🌟 [수정 위치 1] 외부 Setup.xml에서 시리얼 포트 및 카메라 설정 읽기
                string comPort = "COM4";
                int baudRate = 115200;
                int exposure = 5;
                int lineRate = 50000;
                LoadSetupXml(ref comPort, ref baudRate, ref exposure, ref lineRate); // XML 파싱 함수 호출

                _ldpd = new LdPdController();
                if (_ldpd.Connect(comPort, baudRate)) //
                {
                    _ldpd.SetIntensity(50); // 기본 50% 세팅
                }
                else
                {
                    Console.WriteLine($"[Warning] LDPD Laser Port({comPort}) Connect Failed.");
                }
                // Galvo 리소스 추출 및 초기화
                ExtractEmbeddedResources();
                _galvo = new GalvoController();
                _galvo.Initialize("RTC4D2.hex", "cor_1to1.ctb");

                // Euresys Frame Grabber 초기화
                int status = McOpenDriver(null);
                if (status != 0)
                {
                    Console.WriteLine($"[MultiCam] 드라이버 오픈 실패. Error Code: {status}");
                    return false;
                }

                // 🌟 보드 자동 탐색
                string detectedBoard = FindAvailableBoardName();

                // 자동 감지된 보드명으로 채널 생성
                int chStatus = McCreateChannel(detectedBoard, out _channelHandle);
                if (chStatus != 0 || _channelHandle == 0)
                {
                    // 보드명 직접 전달 실패 시 인덱스 기반(Board0)으로 Fallback 시도
                    Console.WriteLine($"[MultiCam] '{detectedBoard}' 채널 생성 실패 -> 'Board0' 재시도");
                    McCreateChannel("Board0", out _channelHandle);
                }

                McSetParamString(_channelHandle, "BoardTopology", "MONO");
                McSetParamString(_channelHandle, "Connector", "M");
                McSetParamInt(_channelHandle, "ImageSizeX", _depthSize);
                McSetParamInt(_channelHandle, "ImageSizeY", 1);
                McSetParamString(_channelHandle, "TrigMode", "HARD");
                McSetParamString(_channelHandle, "TrigEdge", "GOHIGH");
                McSetParamInt(_channelHandle, "Exposure", exposure);   // XML 설정 적용
                McSetParamInt(_channelHandle, "LineRate", lineRate);   // XML 설정 적용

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
        /// <summary>
        /// 🌟 [수정 위치 2] DC Background Spectrum 자동 캡처 함수 (신규 추가)
        /// </summary>
        public bool CaptureBackground(int numAverages = 16)
        {
            if (!_isInitialized) return false;

            try
            {
                _ldpd?.SetLaserOnOff(true);
                _galvo?.MoveToSpot(0, 0);
                Thread.Sleep(50); // 광원 안정화

                ushort[] rawSpectrum = new ushort[_depthSize];
                double[] accumSpectrum = new double[_depthSize];

                int validFrames = 0;
                for (int avg = 0; avg < numAverages; avg++)
                {
                    if (FetchRawSpectrumFromGrabber(rawSpectrum))
                    {
                        for (int i = 0; i < _depthSize; i++) accumSpectrum[i] += rawSpectrum[i];
                        validFrames++;
                    }
                    Thread.Sleep(5);
                }

                if (!_isLive) _ldpd?.SetLaserOnOff(false);

                if (validFrames > 0)
                {
                    for (int i = 0; i < _depthSize; i++)
                    {
                        _backgroundSpectrum[i] = (float)(accumSpectrum[i] / validFrames);
                    }
                    return true;
                }
                return false;
            }
            catch { return false; }
        }
        /// <summary>
        /// 외부 실행 디렉터리의 Setup.xml을 다루는 파싱 및 생성 메서드
        /// </summary>
        private void LoadSetupXml(ref string comPort, ref int baudRate, ref int exposure, ref int lineRate)
        {
            try
            {
                string xmlPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Setup.xml");

                if (!File.Exists(xmlPath))
                {
                    CreateDefaultSetupXml(xmlPath);
                }

                XDocument doc = XDocument.Load(xmlPath);

                // Light Node
                var lightNode = doc.Root?.Element("Light") ?? doc.Root?.Element("Setup")?.Element("Light");
                if (lightNode != null)
                {
                    var portElem = lightNode.Element("Port") ?? lightNode.Element("ComPort");
                    var baudElem = lightNode.Element("BaudRate");

                    if (portElem != null && !string.IsNullOrEmpty(portElem.Value)) comPort = portElem.Value.Trim();
                    if (baudElem != null && int.TryParse(baudElem.Value, out int pBaud)) baudRate = pBaud;
                }

                // Camera Node
                var camNode = doc.Root?.Element("Camera") ?? doc.Root?.Element("Setup")?.Element("Camera");
                if (camNode != null)
                {
                    var expElem = camNode.Element("Exposure");
                    var lineElem = camNode.Element("LineRate");

                    if (expElem != null && int.TryParse(expElem.Value, out int pExp)) exposure = pExp;
                    if (lineElem != null && int.TryParse(lineElem.Value, out int pLine)) lineRate = pLine;
                }

                Console.WriteLine($"[Config] Loaded Setup.xml -> Port: {comPort}, Baud: {baudRate}, Exposure: {exposure}, LineRate: {lineRate}");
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
                            new XElement("Port", "COM5"),
                            new XElement("BaudRate", "115200")
                        ),
                        new XElement("Camera",
                            new XElement("LineRate", 50000),
                            new XElement("Exposure", 5)
                        )
                    )
                );
                defaultDoc.Save(filePath);
                Console.WriteLine($"[Config] Default Setup.xml created at {filePath}");
            }
            catch { /* 무시 */ }
        }

        private void ExtractEmbeddedResources()
        {
            string[] resourceFiles = { "RTC4D2.hex", "cor_1to1.ctb" };
            Assembly assembly = Assembly.GetExecutingAssembly();
            string resourcePrefix = "OctEngine_Ascan.Lib.";

            foreach (string fileName in resourceFiles)
            {
                string outputPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, fileName);
                if (File.Exists(outputPath)) continue;

                string fullResourceName = resourcePrefix + fileName;
                using (Stream stream = assembly.GetManifestResourceStream(fullResourceName))
                {
                    if (stream == null) continue;
                    using (FileStream fileStream = File.Create(outputPath))
                    {
                        stream.CopyTo(fileStream);
                    }
                }
            }
        }
        private string FindAvailableBoardName()
        {
            try
            {
                // 0은 전체 MultiCam 드라이버 컨텍스트 (MC_CONFIGURATION)
                int status = McGetParamInt(0, "BoardCount", out int boardCount);
                if (status != 0 || boardCount <= 0)
                {
                    Console.WriteLine("[Warning] Euresys GrabLink 보드가 감지되지 않았습니다. 기본값 'Board0' 시도.");
                    return "Board0";
                }

                Console.WriteLine($"[MultiCam] 감지된 프레임 그래버 보드 수: {boardCount}");

                // 보드가 1개 이상이면 0번 보드(첫 번째 보드)를 지정
                return "Board0";
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[MultiCam] 보드 감지 예외 발생: {ex.Message}. 기본값 'Board0' 사용.");
                return "Board0";
            }
        }
        public void StartLive()
        {
            if (!_isInitialized || _isLive) return;

            McSetParamString(_channelHandle, "ChannelState", "ACTIVE");
            _ldpd?.SetLaserOnOff(true);
            _galvo?.MoveToSpot(0, 0);

            _isLive = true;
            _cts = new CancellationTokenSource();

            Task.Run(() => HardwareAcquisitionLoop(_cts.Token), _cts.Token);
        }
        // HardwareOctEngine.cs 내부
        public void MoveGalvoTo(short x, short y)
        {
            if (_galvo != null && _galvo.IsInitialized)
            {
                _galvo.MoveToSpot(x, y); // RTC4Wrap.goto_xy(x, y) 호출
            }
        }
        public void StopLive()
        {
            if (!_isLive) return;

            McSetParamString(_channelHandle, "ChannelState", "IDLE");
            _ldpd?.SetLaserOnOff(false);
            _galvo?.Stop();

            _isLive = false;
            _cts?.Cancel();
        }
        public async Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames)
        {
            int depth = _depthSize; // 2048
            byte[] volumeBuffer = new byte[xLines * yFrames * depth];

            return await Task.Run(() =>
            {
                // 1. 레이저 ON
                _ldpd?.SetLaserOnOff(true);

                // 2. Galvo List 스캔 실행
                _galvo?.ExecuteListScan(startX, endX, startY, pitchY, yFrames);

                // 3. Euresys Frame Grabber에서 (xLines * yFrames) 라인 수집 & DSP 변환
                // 실제로는 그래버 버퍼 포인터에서 라인별로 ProcessRawToAscan 수행 후 volumeBuffer에 복사
                // (하드웨어 트리거가 붙어있다면 라인별로 차례대로 복사됨)

                // TODO: 장비 연동 시 프레임 그래버 수신 대기 및 버퍼 채우기 루틴 연결

                // 4. 레이저 OFF 및 Galvo 정지
                _galvo?.Stop();
                _ldpd?.SetLaserOnOff(false);

                return volumeBuffer;
            });
        }
        private async Task HardwareAcquisitionLoop(CancellationToken token)
        {
            ushort[] rawSpectrum = new ushort[_depthSize];

            while (!token.IsCancellationRequested && _isLive)
            {
                bool grabSuccess = FetchRawSpectrumFromGrabber(rawSpectrum);

                if (grabSuccess)
                {
                    ProcessRawToAscan(rawSpectrum, _processedAscanBuffer);
                    AscanReceived?.Invoke(this, new AscanDataEventArgs(_processedAscanBuffer, rawSpectrum));
                }

                await Task.Delay(16, token).ConfigureAwait(false);
            }
        }
        // HardwareOctEngine.cs 내부에 추가

        /// <summary>
        /// 외부(UI 등)에서 레이저 포트 변경 요청 시 재연결
        /// </summary>
        public bool ReconnectLaser(string portName, int baudRate = 115200)
        {
            try
            {
                _ldpd?.Disconnect();
                _ldpd = new LdPdController();
                bool connected = _ldpd.Connect(portName, baudRate);
                if (connected)
                {
                    Console.WriteLine($"[HardwareOctEngine] Laser reconnected to {portName}");
                }
                return connected;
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
            bool result = _ldpd.Connect(portName, baudRate, out detailLog);
            return result;
        }

        /// <summary>
        /// 레이저 세기(0~100%) 조절
        /// </summary>
        public void SetLaserIntensity(int percent)
        {
            _ldpd?.SetIntensity(percent);
        }
        private bool FetchRawSpectrumFromGrabber(ushort[] buffer)
        {
            try
            {
                McGetParamPtr(_channelHandle, "ImagePointer", out IntPtr imgPtr);
                if (imgPtr == IntPtr.Zero) return false;

                // ushort[] 버퍼는 short[]로 캐스팅하지 않고 short[] 임시 버퍼나 unsafe/블록 복사를 사용합니다.
                short[] temp = new short[_depthSize];
                Marshal.Copy(imgPtr, temp, 0, _depthSize);
                Buffer.BlockCopy(temp, 0, buffer, 0, _depthSize * sizeof(ushort));
                return true;
            }
            catch
            {
                return false;
            }
        }

        private void ProcessRawToAscan(ushort[] raw, byte[] outputAscan)
        {
            int n = raw.Length;
            double[] real = new double[n];
            double[] imag = new double[n];

            for (int i = 0; i < n; i++)
            {
                _kResampledSpectrum[i] = raw[i] - _backgroundSpectrum[i];
            }

            for (int i = 0; i < n; i++)
            {
                int idx = _resamplingMap[i];
                double frac = _resamplingFrac[i];

                double val1 = _kResampledSpectrum[idx];
                double val2 = (idx < n - 1) ? _kResampledSpectrum[idx + 1] : val1;

                double interpolatedVal = val1 + frac * (val2 - val1);
                real[i] = interpolatedVal * _hanningWindow[i];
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

        private void InitHanningWindow(int size)
        {
            _hanningWindow = new float[size];
            for (int i = 0; i < size; i++)
            {
                _hanningWindow[i] = (float)(0.5 * (1.0 - Math.Cos(2.0 * Math.PI * i / (size - 1))));
            }
        }

        private void InitKSpaceResamplingMap(int size)
        {
            _resamplingMap = new int[size];
            _resamplingFrac = new double[size];

            double lambdaStart = 800.0;
            double lambdaEnd = 900.0;

            double kMin = 2.0 * Math.PI / lambdaEnd;
            double kMax = 2.0 * Math.PI / lambdaStart;
            double dK = (kMax - kMin) / (size - 1);

            for (int i = 0; i < size; i++)
            {
                double targetK = kMin + i * dK;
                double targetLambda = (2.0 * Math.PI) / targetK;

                double pixelIdx = ((targetLambda - lambdaStart) / (lambdaEnd - lambdaStart)) * (size - 1);
                pixelIdx = Math.Min(size - 1, Math.Max(0, pixelIdx));

                int baseIdx = (int)Math.Floor(pixelIdx);
                double frac = pixelIdx - baseIdx;

                if (baseIdx >= size - 1)
                {
                    baseIdx = size - 2;
                    frac = 1.0;
                }

                _resamplingMap[i] = baseIdx;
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
                double ang = 2 * Math.PI / len * -1;
                double wlen_r = Math.Cos(ang);
                double wlen_i = Math.Sin(ang);

                for (int i = 0; i < n; i += len)
                {
                    double w_r = 1.0;
                    double w_i = 0.0;

                    for (int j = 0; j < len / 2; j++)
                    {
                        int u = i + j;
                        int v = i + j + len / 2;

                        double vr = real[v] * w_r - imag[v] * w_i;
                        double vi = real[v] * w_i + imag[v] * w_r;

                        real[v] = real[u] - vr;
                        imag[v] = imag[u] - vi;
                        real[u] += vr;
                        imag[u] += vi;

                        double w_r_next = w_r * wlen_r - w_i * wlen_i;
                        double w_i_next = w_r * wlen_i + w_i * wlen_r;
                        w_r = w_r_next;
                        w_i = w_i_next;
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
            _ldpd?.Disconnect();
            _galvo?.Stop(); 
            _cts?.Dispose(); 
        }
    }
}