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
        private bool _isOpen = false;
        private bool _useHardwareTrigger = true;
        private readonly Random _rand = new Random();

        // SDK 실장 전 테스트 모드 여부 (실제 SDK 연동 시 false로 전환)
        public bool SimulationMode { get; set; } = true;
        public bool IsOpen => _isOpen;

        public bool Initialize(int pixelCount, int exposureUs, int lineRateHz)
        {
            _pixelCount = pixelCount;

            if (SimulationMode)
            {
                _isOpen = true;
                Console.WriteLine($"[Spectrometer] Simulation Mode Open (Pixels: {pixelCount}, Exp: {exposureUs}us, Rate: {lineRateHz}Hz)");
                return true;
            }

            // TODO: Wasatch / e2v OctoPlus USB3 SDK 디바이스 오픈, Exposure, LineRate 설정
            _isOpen = true;
            return true;
        }

        /// <summary>
        /// 트리거 모드 전환 (1D 정렬 프리뷰 시 Free-Run(false), B/C-Scan 시 External Trigger(true))
        /// </summary>
        public void SetExternalTriggerMode(bool enableHardwareTrigger)
        {
            _useHardwareTrigger = enableHardwareTrigger;
            if (SimulationMode) return;

            // TODO: 분광기 SDK의 External Trigger On/Off 파라미터 설정
        }

        public void StartAcquisition(int expectedTotalLines = 0)
        {
            if (!_isOpen) return;
            // TODO: SDK 링 버퍼 오픈 및 프레임 수집 대기(Arming) 시작
        }

        public void StopAcquisition()
        {
            if (!_isOpen) return;
            // TODO: SDK 스트리밍 정지
        }

        /// <summary>
        /// 단발 Raw 스펙트럼 1라인 수신 (Live 정렬 및 Background 캡처용)
        /// </summary>
        public bool FetchSingleLine(ushort[] buffer, int timeoutMs = 100)
        {
            if (!_isOpen || buffer == null || buffer.Length < _pixelCount) return false;

            if (SimulationMode)
            {
                // 테스트용 가상 간섭 무늬(사인파 + 노이즈) 생성
                for (int i = 0; i < _pixelCount; i++)
                {
                    double fringe = 2000 + 800 * Math.Cos(i * 0.25) + _rand.Next(0, 100);
                    buffer[i] = (ushort)Math.Max(0, Math.Min(65535, fringe));
                }
                return true;
            }

            // TODO: SDK에서 최신 스펙트럼 1라인 복사
            return false;
        }

        /// <summary>
        /// 하드웨어 트리거 기반 B-Scan 1프레임(xLines + flybackSamples 라인) 일괄 수신
        /// </summary>
        public bool FetchFrameLines(ushort[][] frameLines, int lineCount, int timeoutMs = 1000)
        {
            if (!_isOpen) return false;

            if (SimulationMode)
            {
                for (int l = 0; l < lineCount; l++)
                {
                    FetchSingleLine(frameLines[l], timeoutMs);
                }
                Thread.Sleep(5); // 가상 수집 지연
                return true;
            }

            // TODO: SDK 콜백 큐 또는 링 버퍼에서 lineCount 만큼의 스펙트럼을 꺼내 frameLines에 복사
            return false;
        }

        public void Dispose()
        {
            StopAcquisition();
            _isOpen = false;
        }
    }
}