using System;
using System.Collections.Generic;
using System.Text;
using System.Threading.Tasks;
using OctEngine_Ascan.Models;

namespace OctEngine_Ascan.Interfaces
{
    public interface IOctAcquisitionEngine : IDisposable
    {
        /// <summary>
        /// 실시간 A-Scan 데이터 수신 이벤트
        /// </summary>
        event EventHandler<AscanDataEventArgs> AscanReceived;
        event EventHandler<BscanDataEventArgs> BscanReceived;

        /// <summary>
        /// 하드웨어 및 내부 버퍼 초기화
        /// </summary>
        bool Initialize(int depthPoints = 2048);
        bool CaptureBackground(int numAverages = 16);

        /// <summary>
        /// 실시간 라이브 수신 시작
        /// </summary>
        void StartLive();

        /// <summary>
        /// 실시간 라이브 수신 정지
        /// </summary>
        void StopLive();

        /// <summary>
        /// 현재 동작 상태 (Live 중인지 여부)
        /// </summary>
        bool IsLive { get; }

        Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames);
    }
}
