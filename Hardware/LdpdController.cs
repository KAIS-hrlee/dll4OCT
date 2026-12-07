using System;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace OctEngine_Ascan.Hardware
{
    /// <summary>
    /// LDPD (Laser Diode / Light Controller) RS-232 시리얼 제어 클래스
    /// </summary>
    public class LdPdController : IDisposable
    {
        private SerialPort _serialPort;
        public bool IsConnected => _serialPort != null && _serialPort.IsOpen;

        /// <summary>
        /// 시리얼 포트 연결 (기본값: COM4, 115200bps)
        /// </summary>
        public bool Connect(string portName = "COM4", int baudRate = 115200)
        {
            try
            {
                if (_serialPort != null)
                {
                    if (_serialPort.IsOpen) _serialPort.Close();
                    _serialPort.Dispose();
                }

                _serialPort = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One)
                {
                    ReadTimeout = 1000,
                    WriteTimeout = 1000,
                    DtrEnable = true, // USB 칩셋 활성화
                    RtsEnable = true,
                    NewLine = "\r\n"
                };

                _serialPort.Open();

                // 연결 직후 응답 확인 및 테스트
                if (_serialPort.IsOpen)
                {
                    // 버퍼 정리
                    _serialPort.DiscardInBuffer();
                    _serialPort.DiscardOutBuffer();

                    // 기기 초기화 커맨드 전송
                    Thread.Sleep(100);
                    SendCommand(":about"); // 상태 파라미터 조회
                    return true; // 포트가 정상 오픈되었으면 일단 연결 성공 처리!
                }
                return false;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[LDPD Connect Error] {ex.Message}");
                return false;
            }
        }

        public bool Connect(string portName, int baudRate, out string errorReason)
        {
            errorReason = "";
            try
            {
                // 1. 현재 PC에 존재하는 실제 COM 포트 목록 검사
                string[] availablePorts = SerialPort.GetPortNames();
                if (!Array.Exists(availablePorts, p => p.Equals(portName, StringComparison.OrdinalIgnoreCase)))
                {
                    errorReason = $"존재하지 않는 포트입니다. (현재 PC 인식 포트: {string.Join(", ", availablePorts)})";
                    return false;
                }

                if (_serialPort != null)
                {
                    if (_serialPort.IsOpen) _serialPort.Close();
                    _serialPort.Dispose();
                    _serialPort = null;
                }

                _serialPort = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One)
                {
                    ReadTimeout = 1000,
                    WriteTimeout = 1000,
                    DtrEnable = true,
                    RtsEnable = true,
                    NewLine = "\r\n"
                };

                _serialPort.Open();

                if (_serialPort.IsOpen)
                {
                    errorReason = "포트 Open 성공";
                    return true;
                }

                errorReason = "포트를 열 수 없습니다.";
                return false;
            }
            catch (UnauthorizedAccessException uex)
            {
                // 다른 프로그램(LDPD1.72.exe, PuTTY 등)이 이미 포트를 쥐고 있을 때 발생
                errorReason = $"포트가 다른 프로세스에 점유되어 있습니다: {uex.Message}";
                return false;
            }
            catch (ArgumentException aex)
            {
                errorReason = $"포트 이름 형식이 잘못되었습니다: {aex.Message}";
                return false;
            }
            catch (Exception ex)
            {
                errorReason = $"연결 예외 발생: {ex.Message}";
                return false;
            }
        }

        /// <summary>
        /// 레이저 출력 세기 제어 (0 ~ 100%)
        /// :bias a b c (a: 전류치 0~65535, b: limit 65535, c: 1)
        /// </summary>
        public bool SetIntensity(int percent)
        {
            if (!IsConnected) return false;

            try
            {
                if (percent <= 0)
                {
                    // 출력이 0이면 레이저 OFF
                    SetLaserOnOff(false);
                }
                else
                {
                    // 1. 밝기(0~100%)를 0~65535 범위로 변환
                    int currentDAC = (int)((percent / 100.0) * 65535.0);
                    currentDAC = Math.Min(65535, Math.Max(0, currentDAC));

                    // 2. 바이어스 전류 인가: :bias a b c
                    // a: Iset, b: Ilimit(65535), c: 1
                    string biasCmd = $":bias {currentDAC} 65535 1";
                    SendCommand(biasCmd);

                    // 3. 레이저 구동 시작
                    SetLaserOnOff(true);
                }
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[LDPD SetIntensity Error] {ex.Message}");
                return false;
            }
        }

        public void Disconnect()
        {
            if (_serialPort != null && _serialPort.IsOpen)
            {
                try
                {
                    SetLaserOnOff(false);
                }
                catch { }
                _serialPort.Close();
                _serialPort.Dispose();
                _serialPort = null;
            }
        }
        // LdpdController.cs 내부 추가
        public bool SetLaserOnOff(bool on)
        {
            if (!IsConnected) return false;
            string cmd = on ? ":auto on" : ":auto off";
            return SendCommand(cmd);
        }

        public bool SetLaserPower(int level)
        {
            int percent = (int)((level / 255.0) * 100.0);
            return SetIntensity(percent);
        }
        /// <summary>
        /// 명령어 송신 (앞에 ':' 붙이고 뒤에 '\r\n' 추가)
        /// </summary>
        private bool SendCommand(string command)
        {
            try
            {
                if (!IsConnected) return false;

                // 시작 문자 ':' 보정 및 CRLF 전송
                string packet = command.StartsWith(":") ? command : $":{command}";
                packet += "\r\n";

                byte[] bytes = Encoding.ASCII.GetBytes(packet);
                _serialPort.Write(bytes, 0, bytes.Length);

                System.Threading.Thread.Sleep(200);
                if (_serialPort.BytesToRead > 0)
                {
                    string response = _serialPort.ReadExisting();
                    Console.WriteLine($"[LDPD RX] {response.Trim()}");
                    return response.Contains("[OK]") || response.Contains("started") || response.Contains("TEC");
                }
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[LDPD Command Error] {ex.Message}");
                return false;
            }
        }

        public void Dispose()
        {
            Disconnect();
        }
    }
}