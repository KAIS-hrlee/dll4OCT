using System;
using System.Collections.Generic;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using OctEngine_Ascan.Interfaces;
using OctEngine_Ascan.Models;

namespace OctEngine_Ascan.Engines
{
    public class DummyOctEngine : IOctAcquisitionEngine
    {
        public event EventHandler<AscanDataEventArgs> AscanReceived;
        public event EventHandler<BscanDataEventArgs> BscanReceived;

        private bool _isLive = false;
        private CancellationTokenSource _cts;
        private int _depthSize = 2048;
        private readonly Random _rand = new Random();

        public bool IsLive => _isLive;

        public bool Initialize(int depthPoints = 2048)
        {
            _depthSize = depthPoints;
            return true;
        }

        public void StartLive()
        {
            if (_isLive) return;
            _isLive = true;
            _cts = new CancellationTokenSource();

            // 백그라운드 태스크에서 가상의 A-Scan 신호 생성 시작
            Task.Run(() => GenerateLoop(_cts.Token), _cts.Token);
        }

        public void StopLive()
        {
            if (!_isLive) return;
            _isLive = false;
            _cts?.Cancel();
        }

        private async Task GenerateLoop(CancellationToken token)
        {
            byte[] ascanBuffer = new byte[_depthSize];

            while (!token.IsCancellationRequested && _isLive)
            {
                // 시간 흐름에 따라 살짝 움직이는 가상의 피크(Peak) 위치 계산
                double phase = (DateTime.Now.Ticks / 100000.0) % (Math.PI * 2);
                int peak1Pos = (int)(_depthSize * 0.35 + Math.Sin(phase) * 15);
                int peak2Pos = (int)(_depthSize * 0.65 + Math.Cos(phase) * 10);

                for (int i = 0; i < _depthSize; i++)
                {
                    // 1. 기본 바닥 노이즈 (10 ~ 25)
                    double val = 15 + _rand.NextDouble() * 10;

                    // 2. 첫 번째 표면 Peak (가우시안 분포 곡선)
                    val += 190 * Math.Exp(-Math.Pow((i - peak1Pos) / 10.0, 2));

                    // 3. 두 번째 내부 Layer Peak
                    val += 140 * Math.Exp(-Math.Pow((i - peak2Pos) / 12.0, 2));

                    ascanBuffer[i] = (byte)Math.Min(255, Math.Max(0, val));
                }

                // 이벤트로 A-Scan 데이터 전송
                AscanReceived?.Invoke(this, new AscanDataEventArgs(ascanBuffer));

                // 약 60 FPS (16ms 주기로 데이터 생성)
                await Task.Delay(16, token).ConfigureAwait(false);
            }
        }

        public void Dispose()
        {
            StopLive();
            _cts?.Dispose();
        }

        // DummyOctEngine.cs 내부에 추가
        public async Task<byte[]> AcquireVolumeDataAsync(short startX, short endX, short startY, short pitchY, int xLines, int yFrames)
        {
            // 장비가 없을 때 테스트용 빈(더미) 볼륨 버퍼 반환
            return await Task.Run(() => new byte[xLines * yFrames * _depthSize]);
        }

        public bool CaptureBackground(int numAverages = 16)
        {
            throw new NotImplementedException();
        }
    }
}
