using System;
using System.Diagnostics;
using System.Linq;
using System.Threading;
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
    /// NI-USB-6211 기반 2축 갈보 스캐너(AO0, AO1) 및 분광기 라인 트리거(CTR0) 정밀 동기 제어기
    /// (미러 초기 안정화 대기, 서보 지연 선형 연장, 물리 mm <-> Voltage 교정 포함)
    /// </summary>
    public class GalvoController : IDisposable
    {
        // NI USB-6211 하드웨어 DAC 고정 전압 범위 (±10V)
        private const double HardwareDacLimitVolts = 10.0;
        private const double ReferenceShortSpan = 32000.0; // -16000 ~ +16000 기본 스캔 폭

        private string _deviceName = "Dev1";
        private double _maxSafeVoltage = 5.0;  // 갈보 드라이버 보호용 소프트웨어 안전 클램프 (±V)
        private double _lineRateHz = 50000.0;

        private bool _isInitialized = false;
        private bool _isScanning = false;
        private bool _isSimulatedDevice = false;

        private short _currentX = 0;
        private short _currentY = 0;
        private double _currentXMm = 0.0;
        private double _currentYMm = 0.0;

        private DaqTask _aoScanTask;
        private DaqTask _triggerTask;

        public event Action<string> LogGenerated;

        /// <summary>물리 1 mm 이동당 갈보 인가 전압 (default.json 기준: 4V = 4mm -> 1.0 V/mm)</summary>
        public double VoltsPerMmX { get; set; } = 1.0;
        public double VoltsPerMmY { get; set; } = 1.0;

        /// <summary>광축 중심(0 mm, 0 mm) 정렬용 영점 오프셋 전압 (V)</summary>
        public double OffsetVoltsX { get; set; } = 0.0;
        public double OffsetVoltsY { get; set; } = 0.0;

        /// <summary>갈보 미러 장착 방향에 따른 축 반전 여부</summary>
        public bool InvertAxisX { get; set; } = false;
        public bool InvertAxisY { get; set; } = false;

        /// <summary>short 기본 스캔(-16000 ~ +16000)이 대응하는 기준 물리 FOV (mm)</summary>
        public double DefaultFovXMm { get; set; } = 4.0;
        public double DefaultFovYMm { get; set; } = 4.0;

        /// <summary>서보 지연에 의한 우측 끝단 접힘 방지용 등속 선형 연장 샘플 수 (default.json: 20)</summary>
        public int ImagingTailSamples { get; set; } = 20;

        /// <summary>실제 미러 서보 지연 보상용 프레임 추출 시작 오프셋 (0 ~ ImagingTailSamples)</summary>
        public int ServoLagSamples { get; set; } = 0;

        /// <summary>스캔 시작 전 시작 좌표로 선행 이동 후 미러 진동 감쇠 대기 시간 (default.json: 200ms)</summary>
        public int SettlingTimeMs { get; set; } = 200;

        /// <summary>NI MAX 가상 디바이스에서도 SettlingTimeMs 대기를 강제 실행할지 여부 (기본 false)</summary>
        public bool ForceSettlingInSimulation { get; set; } = false;

        /// <summary>카운터 펄스 출력 단자 (빈 문자열이면 보드 기본 CTR0 OUT 사용, 배선에 따라 "PFI4" 등 지정 가능)</summary>
        public string TriggerOutputTerminal { get; set; } = string.Empty;

        public double TriggerDutyCycle { get; set; } = 0.5;
        public bool TriggerIdleLow { get; set; } = true;

        /// <summary>직전 실행된 스캔의 실제 물리 가로·세로 폭 (mm)</summary>
        public double LastScanFovXMm { get; private set; } = 4.0;
        public double LastScanFovYMm { get; private set; } = 4.0;

        public bool IsInitialized => _isInitialized;
        public bool IsScanning => _isScanning;
        public bool IsSimulatedDevice => _isSimulatedDevice;
        public double MaxSafeVoltage => _maxSafeVoltage;

        public int EffectiveImagingTailSamples => Math.Max(0, ImagingTailSamples);
        public int EffectiveServoLagSamples => ClampInt(ServoLagSamples, 0, EffectiveImagingTailSamples);

        /// <summary>
        /// 분광기가 1 B-Scan 프레임당 수신해야 하는 총 라인 트리거 개수 (유효 라인 + 선형 Tail + Flyback)
        /// </summary>
        public int GetTotalSamplesPerFrame(int xLines, int flybackSamples)
        {
            return Math.Max(1, xLines) + EffectiveImagingTailSamples + Math.Max(2, flybackSamples);
        }

        private void Log(string msg)
        {
            Console.WriteLine(msg);
            Trace.WriteLine(msg);
            LogGenerated?.Invoke(msg);
        }

        public GalvoStatusInfo GetCurrentStatus()
        {
            bool devicePresent = false;
            try { devicePresent = DaqSystem.Local.Devices.Contains(_deviceName); } catch { }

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

        public bool Initialize(string deviceName = "Dev1", double maxSafeVoltage = 5.0, double lineRateHz = 50000.0)
        {
            Stop();

            try
            {
                _deviceName = string.IsNullOrWhiteSpace(deviceName) ? "Dev1" : deviceName.Trim();
                _maxSafeVoltage = ClampDouble(maxSafeVoltage, 0.5, HardwareDacLimitVolts);
                _lineRateHz = Math.Max(1000.0, lineRateHz);

                string[] devices = DaqSystem.Local.Devices;
                if (!devices.Contains(_deviceName))
                {
                    Log($"[Galvo] NI-DAQ Device '{_deviceName}' not found. (Detected: {string.Join(", ", devices)})");
                    _isInitialized = false;
                    return false;
                }

                _isSimulatedDevice = DetectSimulatedDevice(_deviceName);
                _isInitialized = true;

                // 초기 원점(광축 중심 0mm, 0mm) 정렬
                MoveToSpotMm(0.0, 0.0);

                string simTag = _isSimulatedDevice ? "SIM" : "HW";
                Log($"[Galvo] NI-USB-6211 ({_deviceName}, {simTag}) Initialized | DAC: ±10V (Safe: ±{_maxSafeVoltage:F1}V), " +
                    $"Scale: {VoltsPerMmX:F2}/{VoltsPerMmY:F2} V/mm, RefFOV: {DefaultFovXMm:F1}x{DefaultFovYMm:F1}mm, " +
                    $"Tail: {EffectiveImagingTailSamples}, Lag: {EffectiveServoLagSamples}, Settle: {SettlingTimeMs}ms");
                return true;
            }
            catch (Exception ex)
            {
                Log($"[Galvo] Initialization Exception: {ex.Message}");
                _isInitialized = false;
                return false;
            }
        }

        /// <summary>
        /// short 좌표 기준 단일 Spot 즉시 이동 (-16000 ~ +16000 == -DefaultFov/2 ~ +DefaultFov/2)
        /// </summary>
        public void MoveToSpot(short x = 0, short y = 0)
        {
            if (!_isInitialized) return;
            Stop();

            double xMm = ShortToMmX(x);
            double yMm = ShortToMmY(y);
            if (WriteVoltageImmediate(MmToVoltageX(xMm), MmToVoltageY(yMm)))
            {
                _currentX = x;
                _currentY = y;
                _currentXMm = xMm;
                _currentYMm = yMm;
            }
        }

        /// <summary>
        /// 물리 위치(mm) 기준 단일 Spot 즉시 이동 (카메라 클릭 정렬 및 원점 복귀용)
        /// </summary>
        public void MoveToSpotMm(double xMm, double yMm)
        {
            if (!_isInitialized) return;
            Stop();

            if (WriteVoltageImmediate(MmToVoltageX(xMm), MmToVoltageY(yMm)))
            {
                _currentXMm = xMm;
                _currentYMm = yMm;
                _currentX = MmToShortX(xMm);
                _currentY = MmToShortY(yMm);
            }
        }

        /// <summary>
        /// 실시간 2D B-Scan 라이브 뷰용 연속 스캔 (short 좌표 호환)
        /// </summary>
        public void StartContinuousBScan(short startX, short endX, short fixedY, int xLines = 512, int flybackSamples = 64)
        {
            if (!_isInitialized) return;
            StartContinuousBScanMm(ShortToMmX(startX), ShortToMmX(endX), ShortToMmY(fixedY), xLines, flybackSamples);
        }

        /// <summary>
        /// 실시간 2D B-Scan 라이브 뷰용 연속 스캔 (물리 mm 좌표 기준)
        /// </summary>
        public void StartContinuousBScanMm(double startXMm, double endXMm, double fixedYMm, int xLines = 512, int flybackSamples = 64)
        {
            if (!_isInitialized) return;

            double[,] waveform = BuildRasterWaveformMm(startXMm, endXMm, fixedYMm, fixedYMm, xLines, 1, flybackSamples);
            LastScanFovXMm = Math.Max(0.05, Math.Abs(endXMm - startXMm));

            StartSynchronizedTasks(waveform, SampleQuantityMode.ContinuousSamples);
        }

        /// <summary>
        /// 3D C-Scan 볼륨 수집용 유한(Finite) 라스터 스캔 구동 (short 좌표 호환)
        /// </summary>
        public void ExecuteVolumeScan(short startX, short endX, short startY, short pitchY, int xLines, int yFrames, int flybackSamples = 64)
        {
            if (!_isInitialized) return;

            double startXMm = ShortToMmX(startX);
            double endXMm = ShortToMmX(endX);

            // 기본 전체 FOV 스캔(-16000 ~ +16000) 시 정수 나눗셈(32000 / 512 = 62)으로 인한 1% Y폭 오차를 보정
            double startYMm = ShortToMmY(startY);
            double endYMm;
            if (startX == -16000 && endX == 16000 && startY == -16000 && yFrames > 1 &&
                Math.Abs(pitchY - (32000 / yFrames)) <= 1)
            {
                endYMm = ShortToMmY(16000);
            }
            else
            {
                double endYCounts = startY + (double)Math.Max(0, yFrames - 1) * pitchY;
                endYMm = endYCounts / GetCountsPerMmY();
            }

            ExecuteVolumeScanMm(startXMm, endXMm, startYMm, endYMm, xLines, yFrames, flybackSamples);
        }

        /// <summary>
        /// 3D C-Scan 볼륨 수집용 유한(Finite) 라스터 스캔 구동 (물리 mm 좌표 직결)
        /// </summary>
        public void ExecuteVolumeScanMm(
            double startXMm, double endXMm, double startYMm, double endYMm,
            int xLines, int yFrames, int flybackSamples = 64)
        {
            if (!_isInitialized) return;

            double[,] waveform = BuildRasterWaveformMm(startXMm, endXMm, startYMm, endYMm, xLines, yFrames, flybackSamples);
            LastScanFovXMm = Math.Max(0.05, Math.Abs(endXMm - startXMm));
            LastScanFovYMm = yFrames > 1 ? Math.Max(0.05, Math.Abs(endYMm - startYMm)) : LastScanFovXMm;

            StartSynchronizedTasks(waveform, SampleQuantityMode.FiniteSamples);
        }

        public void ExecuteListScan(short startX, short endX, short startY, short pitchY, int yFrames)
        {
            ExecuteVolumeScan(startX, endX, startY, pitchY, 512, yFrames, 64);
        }

        public void WaitUntilDone(int timeoutMs = 30000)
        {
            _triggerTask?.WaitUntilDone(timeoutMs);
            _aoScanTask?.WaitUntilDone(timeoutMs);
        }

        private void StartSynchronizedTasks(double[,] waveform, SampleQuantityMode mode)
        {
            Stop();

            int totalSamples = waveform.GetLength(1);
            if (totalSamples <= 0) return;

            // 0. 스캔 시작 좌표로 미러 선행 이동 및 물리적 진동 감쇠 대기 (SettlingTimeMs)
            PrePositionAndSettle(waveform[0, 0], waveform[1, 0]);

            string internalClockSource = $"/{_deviceName}/Ctr0InternalOutput";

            try
            {
                // 1. AO 태스크: NI USB-6211 하드웨어 고유 범위(±10V)로 채널 오픈
                _aoScanTask = new DaqTask("GalvoScanAOTask");
                _aoScanTask.AOChannels.CreateVoltageChannel(
                    $"{_deviceName}/ao0", "GalvoX",
                    -HardwareDacLimitVolts, HardwareDacLimitVolts, AOVoltageUnits.Volts);
                _aoScanTask.AOChannels.CreateVoltageChannel(
                    $"{_deviceName}/ao1", "GalvoY",
                    -HardwareDacLimitVolts, HardwareDacLimitVolts, AOVoltageUnits.Volts);

                _aoScanTask.Timing.ConfigureSampleClock(
                    internalClockSource, _lineRateHz,
                    SampleClockActiveEdge.Rising, mode, totalSamples);

                var writer = new AnalogMultiChannelWriter(_aoScanTask.Stream);
                writer.WriteMultiSample(false, waveform);

                // 2. Counter 0 마스터 클럭 & 분광기 외부 라인 트리거 태스크 (내부 20MHz Timebase 자동 분주)
                _triggerTask = new DaqTask("SpectrometerLineTriggerTask");
                COPulseIdleState idleState = TriggerIdleLow ? COPulseIdleState.Low : COPulseIdleState.High;
                double duty = ClampDouble(TriggerDutyCycle, 0.1, 0.9);

                COChannel coChan = _triggerTask.COChannels.CreatePulseChannelFrequency(
                    $"{_deviceName}/ctr0",
                    "LineTrigger",
                    COPulseFrequencyUnits.Hertz,
                    idleState,
                    0.0,
                    _lineRateHz,
                    duty);

                // 배선이 기본 CTR0 OUT(PFI12)이 아닌 특정 PFI 단자(예: PFI4)로 지정된 경우 라우팅 적용
                if (!string.IsNullOrWhiteSpace(TriggerOutputTerminal))
                {
                    coChan.PulseTerminal = FormatTerminalName(TriggerOutputTerminal);
                }

                _triggerTask.Timing.ConfigureImplicit(mode, totalSamples);

                // 3. 반드시 슬레이브(AO) 먼저 무장(Arm) 후 마스터(Counter) 시작 -> 0번 트리거부터 정밀 동기화
                _aoScanTask.Start();
                _triggerTask.Start();
                _isScanning = true;
            }
            catch (DaqException dex)
            {
                Log($"[Galvo] Scan Start Failed: {dex.Message}");
                Stop();
                throw;
            }
        }

        private void PrePositionAndSettle(double startVoltsX, double startVoltsY)
        {
            WriteVoltageImmediate(startVoltsX, startVoltsY);

            int settleMs = Math.Max(0, SettlingTimeMs);
            if (settleMs > 0 && (!_isSimulatedDevice || ForceSettlingInSimulation))
            {
                Thread.Sleep(settleMs);
            }
        }

        private bool WriteVoltageImmediate(double voltsX, double voltsY)
        {
            double safeVX = ClampVoltage(voltsX);
            double safeVY = ClampVoltage(voltsY);

            try
            {
                using (var spotTask = new DaqTask("GalvoSpotTask"))
                {
                    spotTask.AOChannels.CreateVoltageChannel(
                        $"{_deviceName}/ao0", "GalvoX",
                        -HardwareDacLimitVolts, HardwareDacLimitVolts, AOVoltageUnits.Volts);
                    spotTask.AOChannels.CreateVoltageChannel(
                        $"{_deviceName}/ao1", "GalvoY",
                        -HardwareDacLimitVolts, HardwareDacLimitVolts, AOVoltageUnits.Volts);

                    var writer = new AnalogMultiChannelWriter(spotTask.Stream);
                    writer.WriteSingleSample(true, new double[] { safeVX, safeVY });
                }
                return true;
            }
            catch (DaqException dex)
            {
                Log($"[Galvo] WriteVoltageImmediate Error: {dex.Message}");
                return false;
            }
        }

        /// <summary>
        /// 물리 치수(mm) 기반 라스터 파형 생성:
        /// [1] 유효 선형 스캔(xLines) + [2] 서보 지연 보정용 동일 기울기 연장(ImagingTailSamples) + [3] C1 연속 Cosine Flyback
        /// </summary>
        private double[,] BuildRasterWaveformMm(
            double startXMm, double endXMm, double startYMm, double endYMm,
            int xLines, int yFrames, int flybackSamples)
        {
            xLines = Math.Max(1, xLines);
            yFrames = Math.Max(1, yFrames);
            flybackSamples = Math.Max(2, flybackSamples);
            int tailSamples = EffectiveImagingTailSamples;

            int linearSamples = xLines + tailSamples;
            int samplesPerFrame = linearSamples + flybackSamples;
            int totalSamples = samplesPerFrame * yFrames;

            double[,] data = new double[2, totalSamples];

            double vStartX = MmToVoltageX(startXMm);
            double vEndX = MmToVoltageX(endXMm);
            double stepVX = (xLines > 1) ? (vEndX - vStartX) / (xLines - 1) : 0.0;

            double stepYMm = (yFrames > 1) ? (endYMm - startYMm) / (yFrames - 1) : 0.0;

            for (int yIdx = 0; yIdx < yFrames; yIdx++)
            {
                double curYMm = startYMm + yIdx * stepYMm;
                double nextYMm = (yIdx < yFrames - 1) ? (startYMm + (yIdx + 1) * stepYMm) : curYMm;

                double vCurY = MmToVoltageY(curYMm);
                double vNextY = MmToVoltageY(nextYMm);
                int baseOffset = yIdx * samplesPerFrame;

                // 1) 등속 선형 전진 구간 (xLines + ImagingTailSamples까지 동일 기울기 유지)
                for (int i = 0; i < linearSamples; i++)
                {
                    data[0, baseOffset + i] = ClampVoltage(vStartX + i * stepVX);
                    data[1, baseOffset + i] = vCurY;
                }

                // 선형 연장 끝점의 실제 전압에서 출발해 Flyback 전환 시 급격한 전류 스파이크 방지
                double vTailEndX = data[0, baseOffset + linearSamples - 1];

                // 2) 부드러운 Cosine Flyback 복귀 및 다음 Y 프레임 위치 이동
                for (int fIdx = 0; fIdx < flybackSamples; fIdx++)
                {
                    double t = (double)(fIdx + 1) / (flybackSamples + 1);
                    double smoothT = 0.5 * (1.0 - Math.Cos(Math.PI * t));
                    data[0, baseOffset + linearSamples + fIdx] = ClampVoltage(vTailEndX + smoothT * (vStartX - vTailEndX));
                    data[1, baseOffset + linearSamples + fIdx] = ClampVoltage(vCurY + smoothT * (vNextY - vCurY));
                }
            }

            return data;
        }

        #region Physical (mm) <-> Short <-> Voltage Conversion Helpers

        private double GetCountsPerMmX() => ReferenceShortSpan / Math.Max(0.1, DefaultFovXMm);
        private double GetCountsPerMmY() => ReferenceShortSpan / Math.Max(0.1, DefaultFovYMm);

        public double ShortToMmX(short coord) => coord / GetCountsPerMmX();
        public double ShortToMmY(short coord) => coord / GetCountsPerMmY();

        public short MmToShortX(double xMm)
        {
            double counts = Math.Round(xMm * GetCountsPerMmX());
            return (short)ClampDouble(counts, short.MinValue, short.MaxValue);
        }

        public short MmToShortY(double yMm)
        {
            double counts = Math.Round(yMm * GetCountsPerMmY());
            return (short)ClampDouble(counts, short.MinValue, short.MaxValue);
        }

        public double MmToVoltageX(double xMm)
        {
            double sign = InvertAxisX ? -1.0 : 1.0;
            double rawV = (sign * xMm * VoltsPerMmX) + OffsetVoltsX;
            return ClampVoltage(rawV);
        }

        public double MmToVoltageY(double yMm)
        {
            double sign = InvertAxisY ? -1.0 : 1.0;
            double rawV = (sign * yMm * VoltsPerMmY) + OffsetVoltsY;
            return ClampVoltage(rawV);
        }

        private double ClampVoltage(double volts)
        {
            double limit = ClampDouble(_maxSafeVoltage, 0.2, HardwareDacLimitVolts);
            return ClampDouble(volts, -limit, limit);
        }

        private string FormatTerminalName(string terminal)
        {
            string t = terminal.Trim();
            if (t.StartsWith("/")) return t;
            if (t.IndexOf('/') >= 0) return "/" + t;
            return $"/{_deviceName}/{t}";
        }

        private static bool DetectSimulatedDevice(string devName)
        {
            try
            {
                Device dev = DaqSystem.Local.LoadDevice(devName);
                return dev != null && dev.IsSimulated;
            }
            catch
            {
                return false;
            }
        }

        private static double ClampDouble(double val, double min, double max)
        {
            return val < min ? min : (val > max ? max : val);
        }

        private static int ClampInt(int val, int min, int max)
        {
            return val < min ? min : (val > max ? max : val);
        }

        #endregion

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