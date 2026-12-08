using System;
using System.Linq;
using NationalInstruments.DAQmx;
using DaqTask = NationalInstruments.DAQmx.Task;

namespace OctEngine_Ascan.Hardware
{
    public struct GalvoStatusInfo
    {
        public bool IsConnected;
        public bool IsInitialized;
        public bool IsBusy;
        public ushort BufferPosition;
        public short TargetX;
        public short TargetY;
    }

    /// <summary>
    /// NI-USB-6211 기반 2축 갈보 스캐너(AO0, AO1) 및 분광기 라인 트리거(CTR0 -> PFI4) 동기 제어기
    /// </summary>
    public class GalvoController : IDisposable
    {
        private string _deviceName = "Dev1";
        private double _maxVoltage = 5.0;      // 갈보 드라이버 입력 범위 (±5V 또는 ±10V, 최대 ±10V)
        private double _lineRateHz = 50000.0;  // 분광기 A-Scan 라인 레이트 (예: 50 kHz)

        private bool _isInitialized = false;
        private bool _isScanning = false;
        private short _currentX = 0;
        private short _currentY = 0;

        private DaqTask _aoScanTask;
        private DaqTask _triggerTask;

        public bool IsInitialized => _isInitialized;
        public bool IsScanning => _isScanning;

       public GalvoStatusInfo GetCurrentStatus()
        {
            bool devicePresent = DaqSystem.Local.Devices.Contains(_deviceName);
            return new GalvoStatusInfo
            {
                IsConnected = devicePresent,
                IsInitialized = _isInitialized,
                IsBusy = _isScanning && (_aoScanTask != null && !_aoScanTask.IsDone),
                BufferPosition = 0,
                TargetX = _currentX,
                TargetY = _currentY
            };
        }

        /// <summary>
        /// NI-USB-6211 보드 확인 및 원점(0V, 0V) 초기화
        /// </summary>
        public bool Initialize(string deviceName = "Dev1", double maxVoltage = 5.0, double lineRateHz = 50000.0)
        {
            try
            {
                _deviceName = deviceName;
                _maxVoltage = Math.Min(10.0, Math.Max(0.5, maxVoltage));
                _lineRateHz = lineRateHz;

                string[] devices = DaqSystem.Local.Devices;
                if (!devices.Contains(_deviceName))
                {
                    Console.WriteLine($"[Galvo] NI-DAQ Device '{_deviceName}' not found. (Detected: {string.Join(", ", devices)})");
                    _isInitialized = false;
                    return false;
                }

                _isInitialized = true;
                MoveToSpot(0, 0); // 초기 위치 센터 고정
                Console.WriteLine($"[Galvo] NI-USB-6211 ({_deviceName}) Initialized. Range: ±{_maxVoltage}V, Rate: {_lineRateHz}Hz");
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[Galvo] Initialization Exception: {ex.Message}");
                _isInitialized = false;
                return false;
            }
        }

        /// <summary>
        /// 1D A-Scan 정렬 및 배경 노이즈 캡처용 단일 Spot 이동 (On-Demand 즉시 전압 출력)
        /// </summary>
        public void MoveToSpot(short x = 0, short y = 0)
        {
            if (!_isInitialized) return;
            Stop(); // 실행 중인 스캔 태스크가 있으면 먼저 정지하여 채널 점유 해제

            try
            {
                using (var spotTask = new DaqTask("GalvoSpotTask"))
                {
                    spotTask.AOChannels.CreateVoltageChannel($"{_deviceName}/ao0", "GalvoX", -_maxVoltage, _maxVoltage, AOVoltageUnits.Volts);
                    spotTask.AOChannels.CreateVoltageChannel($"{_deviceName}/ao1", "GalvoY", -_maxVoltage, _maxVoltage, AOVoltageUnits.Volts);

                    var writer = new AnalogMultiChannelWriter(spotTask.Stream);
                    writer.WriteSingleSample(true, new double[] { ShortToVoltage(x), ShortToVoltage(y) });
                }

                _currentX = x;
                _currentY = y;
            }
            catch (DaqException dex)
            {
                Console.WriteLine($"[Galvo] MoveToSpot Error: {dex.Message}");
            }
        }

        /// <summary>
        /// 실시간 2D B-Scan 라이브 뷰용 연속 스캔 (정지 명령 전까지 하드웨어 버퍼 재생성 반복)
        /// </summary>
        public void StartContinuousBScan(short startX, short endX, short fixedY, int xLines = 512, int flybackSamples = 64)
        {
            if (!_isInitialized) return;
            double[,] waveform = BuildRasterWaveform(startX, endX, fixedY, 0, xLines, 1, flybackSamples);
            StartSynchronizedTasks(waveform, SampleQuantityMode.ContinuousSamples);
        }

        /// <summary>
        /// 3D C-Scan 볼륨 수집용 유한(Finite) 라스터 스캔 구동
        /// (분광기는 총 (xLines + flybackSamples) * yFrames 개의 트리거를 수신하며, 각 프레임 앞쪽 xLines만 유효 데이터로 추출)
        /// </summary>
        public void ExecuteVolumeScan(short startX, short endX, short startY, short pitchY, int xLines, int yFrames, int flybackSamples = 64)
        {
            if (!_isInitialized) return;
            double[,] waveform = BuildRasterWaveform(startX, endX, startY, pitchY, xLines, yFrames, flybackSamples);
            StartSynchronizedTasks(waveform, SampleQuantityMode.FiniteSamples);
        }

        /// <summary>
        /// 기존 코드 호환용 오버로드 (기본 xLines = 512 적용)
        /// </summary>
        public void ExecuteListScan(short startX, short endX, short startY, short pitchY, int yFrames)
        {
            ExecuteVolumeScan(startX, endX, startY, pitchY, 512, yFrames, 64);
        }

        /// <summary>
        /// 스캔 완료까지 대기 (3D 볼륨 촬영 시 사용)
        /// </summary>
        public void WaitUntilDone(int timeoutMs = 30000)
        {
            _triggerTask?.WaitUntilDone(timeoutMs);
            _aoScanTask?.WaitUntilDone(timeoutMs);
        }

        private void StartSynchronizedTasks(double[,] waveform, SampleQuantityMode mode)
        {
            Stop();

            int totalSamples = waveform.GetLength(1);
            string internalClockSource = $"/{_deviceName}/Ctr0InternalOutput";

            try
            {
                // 1. AO 태스크 설정 (Ctr0InternalOutput의 상승 에지마다 X/Y 전압 동시 갱신)
                _aoScanTask = new DaqTask("GalvoScanAOTask");
                _aoScanTask.AOChannels.CreateVoltageChannel($"{_deviceName}/ao0", "GalvoX", -_maxVoltage, _maxVoltage, AOVoltageUnits.Volts);
                _aoScanTask.AOChannels.CreateVoltageChannel($"{_deviceName}/ao1", "GalvoY", -_maxVoltage, _maxVoltage, AOVoltageUnits.Volts);
                _aoScanTask.Timing.ConfigureSampleClock(internalClockSource, _lineRateHz, SampleClockActiveEdge.Rising, mode, totalSamples);

                var writer = new AnalogMultiChannelWriter(_aoScanTask.Stream);
                writer.WriteMultiSample(false, waveform);

                // 2. Counter 0 태스크 설정 (PFI4 / Pin 6 단자로 분광기 외부 라인 트리거 TTL 펄스 출력)
                _triggerTask = new DaqTask("SpectrometerLineTriggerTask");
                _triggerTask.COChannels.CreatePulseChannelFrequency(
                    $"{_deviceName}/ctr0",
                    "LineTrigger",
                    COPulseFrequencyUnits.Hertz,
                    COPulseIdleState.Low,
                    0.0,
                    _lineRateHz,
                    0.5 // Duty Cycle 50%
                );
                _triggerTask.Timing.ConfigureImplicit(mode, totalSamples);

                // 3. 반드시 슬레이브(AO) 먼저 Start 대기 후 마스터(Counter) Start -> 0번 샘플부터 완벽 동기화
                _aoScanTask.Start();
                _triggerTask.Start();
                _isScanning = true;
            }
            catch (DaqException dex)
            {
                Console.WriteLine($"[Galvo] Scan Start Failed: {dex.Message}");
                Stop();
                throw;
            }
        }

        /// <summary>
        /// X축 선형 스캔 + 부드러운 Flyback 복귀 & Y축 프레임 스텝 파형 생성
        /// </summary>
        private double[,] BuildRasterWaveform(short startX, short endX, short startY, short pitchY, int xLines, int yFrames, int flybackSamples)
        {
            int samplesPerFrame = xLines + flybackSamples;
            int totalSamples = samplesPerFrame * yFrames;
            double[,] data = new double[2, totalSamples]; // [0, i]: X축 전압, [1, i]: Y축 전압

            double vStartX = ShortToVoltage(startX);
            double vEndX = ShortToVoltage(endX);

            for (int yIdx = 0; yIdx < yFrames; yIdx++)
            {
                short curYShort = (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, startY + yIdx * pitchY));
                short nextYShort = (yIdx < yFrames - 1)
                    ? (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, startY + (yIdx + 1) * pitchY))
                    : curYShort;

                double vCurY = ShortToVoltage(curYShort);
                double vNextY = ShortToVoltage(nextYShort);
                int baseOffset = yIdx * samplesPerFrame;

                // 1) 유효 촬영 구간 (startX -> endX 등속 전진)
                for (int xIdx = 0; xIdx < xLines; xIdx++)
                {
                    double t = (xLines > 1) ? (double)xIdx / (xLines - 1) : 0.0;
                    data[0, baseOffset + xIdx] = vStartX + t * (vEndX - vStartX);
                    data[1, baseOffset + xIdx] = vCurY;
                }

                // 2) Flyback 구간 (Cosine 보간으로 미러 급제동 충격 완화 및 다음 Y 라인으로 이동)
                for (int fIdx = 0; fIdx < flybackSamples; fIdx++)
                {
                    double t = (double)(fIdx + 1) / (flybackSamples + 1);
                    double smoothT = 0.5 * (1.0 - Math.Cos(Math.PI * t));
                    data[0, baseOffset + xLines + fIdx] = vEndX + smoothT * (vStartX - vEndX);
                    data[1, baseOffset + xLines + fIdx] = vCurY + smoothT * (vNextY - vCurY);
                }
            }

            return data;
        }

        private double ShortToVoltage(short coord)
        {
            // -32768 ~ +32767 범위를 -_maxVoltage ~ +_maxVoltage 전압으로 매핑
            double normalized = Math.Max(-1.0, Math.Min(1.0, coord / 32767.0));
            return normalized * _maxVoltage;
        }

        public void Stop()
        {
            _isScanning = false;

            try { _triggerTask?.Stop(); } catch { }
            try { _aoScanTask?.Stop(); } catch { }

            _triggerTask?.Dispose();
            _aoScanTask?.Dispose();
            _triggerTask = null;
            _aoScanTask = null;
        }

        public void Dispose()
        {
            Stop();
        }
    }
}