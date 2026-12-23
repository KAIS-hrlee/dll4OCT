using System;
using System.Diagnostics;
using System.Linq;
using NationalInstruments.DAQmx;
using OctEngine_Ascan.Interfaces;
using DaqTask = NationalInstruments.DAQmx.Task;

namespace OctEngine_Ascan.Hardware
{
    public enum NiLightControlMode
    {
        AnalogAttenuator, // Thorlabs V800 등 0~5V 아날로그 광감쇠기 (예: Dev2/ao0)
        DigitalShutter    // TTL 디지털 셔터 / SLD Enable 핀 (예: Dev1/port0/line0)
    }

    /// <summary>
    /// NI-DAQ 아날로그 전압(Thorlabs V800 광감쇠기) 또는 디지털 TTL 라인 기반 광원·감쇠기 제어기
    /// </summary>
    public sealed class NiDaqLightController : IOctLightController
    {
        private readonly NiLightControlMode _mode;
        private readonly string _physicalChannel;
        private readonly double _minVolts;
        private readonly double _maxVolts;
        private readonly bool _invertLogic;

        private bool _isConnected = false;
        private bool _emissionOn = false;
        private int _intensityPercent = 50;

        public event Action<string> LogGenerated;
        public bool IsConnected => _isConnected;

        /// <param name="mode">AnalogAttenuator(AO) 또는 DigitalShutter(DIO)</param>
        /// <param name="physicalChannel">예: "Dev2/ao0" 또는 "Dev1/port0/line0"</param>
        /// <param name="minVolts">AO 최소 전압 (기본 0.0V)</param>
        /// <param name="maxVolts">AO 최대 전압 (Thorlabs V800 기본 5.0V)</param>
        /// <param name="invertLogic">Thorlabs V800처럼 5V가 최대 감쇠(차단)이고 0V가 최대 투과(100%)일 때 true</param>
        public NiDaqLightController(
            NiLightControlMode mode,
            string physicalChannel,
            double minVolts = 0.0,
            double maxVolts = 5.0,
            bool invertLogic = true)
        {
            _mode = mode;
            _physicalChannel = (physicalChannel ?? string.Empty).Trim().TrimStart('/');
            _minVolts = Math.Max(-10.0, Math.Min(10.0, minVolts));
            _maxVolts = Math.Max(_minVolts + 0.1, Math.Min(10.0, maxVolts));
            _invertLogic = invertLogic;
        }

        private void Log(string msg)
        {
            Console.WriteLine(msg);
            Trace.WriteLine(msg);
            LogGenerated?.Invoke(msg);
        }

        public bool Initialize()
        {
            try
            {
                if (string.IsNullOrWhiteSpace(_physicalChannel) || _physicalChannel.IndexOf('/') <= 0)
                {
                    Log($"[NI Light] 잘못된 채널 형식입니다: '{_physicalChannel}' (예: Dev2/ao0 또는 Dev1/port0/line0)");
                    _isConnected = false;
                    return false;
                }

                string devName = _physicalChannel.Split('/')[0];
                if (!DaqSystem.Local.Devices.Contains(devName))
                {
                    Log($"[NI Light] NI-DAQ 디바이스 '{devName}'를 찾을 수 없습니다.");
                    _isConnected = false;
                    return false;
                }

                _isConnected = true;
                _emissionOn = false;
                bool ok = ApplyHardwareOutput();
                if (ok)
                {
                    Log($"[NI Light] {_mode} 준비 완료 ({_physicalChannel}, Invert:{_invertLogic})");
                }
                return ok;
            }
            catch (Exception ex)
            {
                Log($"[NI Light] 초기화 실패: {ex.Message}");
                _isConnected = false;
                return false;
            }
        }

        public bool SetEmission(bool on)
        {
            _emissionOn = on;
            return _isConnected && ApplyHardwareOutput();
        }

        public bool SetIntensity(int percent)
        {
            _intensityPercent = percent < 0 ? 0 : (percent > 100 ? 100 : percent);
            return !_isConnected || ApplyHardwareOutput();
        }

        private bool ApplyHardwareOutput()
        {
            if (!_isConnected) return false;

            try
            {
                if (_mode == NiLightControlMode.AnalogAttenuator)
                {
                    double ratio = _emissionOn ? (_intensityPercent / 100.0) : 0.0;
                    double targetVolts = _invertLogic
                        ? (_maxVolts - ratio * (_maxVolts - _minVolts)) // V800: 0%=5V(차단), 100%=0V(투과)
                        : (_minVolts + ratio * (_maxVolts - _minVolts));

                    using (var aoTask = new DaqTask("OctOpticalAttenuatorTask"))
                    {
                        aoTask.AOChannels.CreateVoltageChannel(_physicalChannel, "AttenuatorAO", -10.0, 10.0, AOVoltageUnits.Volts);
                        var writer = new AnalogSingleChannelWriter(aoTask.Stream);
                        writer.WriteSingleSample(true, targetVolts);
                    }
                }
                else
                {
                    bool active = _emissionOn && (_intensityPercent > 0);
                    bool lineState = _invertLogic ? !active : active;

                    using (var doTask = new DaqTask("OctLaserShutterTask"))
                    {
                        doTask.DOChannels.CreateChannel(_physicalChannel, "ShutterDO", ChannelLineGrouping.OneChannelForEachLine);
                        var writer = new DigitalSingleChannelWriter(doTask.Stream);
                        writer.WriteSingleSampleSingleLine(true, lineState);
                    }
                }
                return true;
            }
            catch (DaqException dex)
            {
                Log($"[NI Light] 출력 갱신 오류({_physicalChannel}): {dex.Message}");
                return false;
            }
        }

        public void Dispose()
        {
            if (_isConnected)
            {
                _emissionOn = false;
                try { ApplyHardwareOutput(); } catch { }
                _isConnected = false;
            }
        }
    }
}