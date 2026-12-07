using System;

namespace OctEngine_Ascan.Models
{
    public class AscanDataEventArgs : EventArgs
    {
        /// <summary>
        /// 처리 완료된 1D A-Scan Depth 데이터 (0~255)
        /// </summary>
        public byte[] ProcessedAscan { get; }

        /// <summary>
        /// Raw Spectrum 데이터 (필요 시 사용)
        /// </summary>
        public ushort[] RawSpectrum { get; }

        public int DepthSize { get; }
        public DateTime Timestamp { get; }

        public AscanDataEventArgs(byte[] processedAscan, ushort[] rawSpectrum = null)
        {
            ProcessedAscan = processedAscan;
            RawSpectrum = rawSpectrum;
            DepthSize = processedAscan?.Length ?? 0;
            Timestamp = DateTime.Now;
        }
    }
}
