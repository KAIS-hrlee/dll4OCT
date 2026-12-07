using System;
using RTC4Import; // RTC4Wrap.cs 네임스페이스 참조

namespace OctEngine_Ascan.Hardware
{
    public struct GalvoStatusInfo
    {
        public bool IsConnected;    // 보드 인식 여부
        public bool IsInitialized;  // 펌웨어/보정파일 로드 완료 여부
        public bool IsBusy;         // 현재 구동(스캔) 중 여부
        public ushort BufferPosition; // 실행 중인 버퍼 위치
        public short TargetX;       // 현재 X 좌표
        public short TargetY;       // 현재 Y 좌표
    }
    public class GalvoController : IDisposable
    {
        private bool _isInitialized = false;
        private short _currentX = 0;
        private short _currentY = 0;
        public bool IsInitialized => _isInitialized;

        // 현재 갈보 상태 조회
        public GalvoStatusInfo GetCurrentStatus()
        {
            GalvoStatusInfo status = new GalvoStatusInfo();
            status.IsConnected = RTC4Wrap.rtc4_count_cards() > 0;
            status.IsInitialized = _isInitialized;
            status.TargetX = _currentX;
            status.TargetY = _currentY;

            if (_isInitialized)
            {
                RTC4Wrap.get_status(out ushort busy, out ushort position);
                status.IsBusy = (busy != 0);
                status.BufferPosition = position;
            }

            return status;
        }
        /// <summary>
        /// RTC4 컨트롤러 보드 초기화 및 펌웨어(Hex) / 보정파일(CTB) 로드
        /// </summary>
        public bool Initialize(string hexPath = "RTC4D2.hex", string ctbPath = "cor_1to1.ctb")
        {
            try
            {
                // 1. RTC4 카드 개수 확인 및 1번 카드 선택
                ushort cardCount = RTC4Wrap.rtc4_count_cards();
                if (cardCount <= 0)
                {
                    Console.WriteLine("[Galvo] RTC4 Card not found!");
                    return false;
                }

                RTC4Wrap.select_rtc(1);

                // 2. RTC4D2.hex 펌웨어 로드
                short err = RTC4Wrap.load_program_file(hexPath);
                if (err != 0)
                {
                    Console.WriteLine($"[Galvo] Firmware load failed. Error Code: {err}");
                    return false;
                }

                // 3. cor_1to1.ctb 보정 테이블 메모리 할당 (1:1 보정)
                err = RTC4Wrap.load_correction_file(ctbPath, 1, 1.0, 1.0, 0.0, 0.0, 0.0);
                if (err != 0)
                {
                    Console.WriteLine($"[Galvo] Correction file load failed. Error Code: {err}");
                    return false;
                }

                RTC4Wrap.select_cor_table(1, 1);

                // 4. 기본 Delay 설정
                RTC4Wrap.set_scanner_delays(100, 100, 0);
                RTC4Wrap.set_laser_delays(10, 10);

                _isInitialized = true;
                Console.WriteLine("[Galvo] RTC4 Galvo Controller Initialized Successfully.");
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
        /// 1D A-Scan용 Spot 좌표 고정 (Center: 0,0)
        /// </summary>
        public void MoveToSpot(short x = 0, short y = 0)
        {
            if (!_isInitialized) return;
            RTC4Wrap.goto_xy(x, y);
        }

        /// <summary>
        /// B/C Scan용 List 버퍼 명령 구동 예시
        /// </summary>
        public void ExecuteListScan(short startX, short endX, short startY, short pitchY, int yFrames)
        {
            if (!_isInitialized) return;

            RTC4Wrap.set_start_list(1);
            RTC4Wrap.set_jump_speed(2000.0);
            RTC4Wrap.set_mark_speed(1000.0);

            // B-Scan / C-Scan 스캔 버퍼 생성
            for (int i = 0; i < yFrames; i++)
            {
                short currentY = (short)(startY + (i * pitchY));
                RTC4Wrap.jump_abs(startX, currentY);
                RTC4Wrap.mark_abs(endX, currentY);
            }

            RTC4Wrap.set_end_of_list();
            RTC4Wrap.execute_list(1);
        }

        public void Stop()
        {
            if (_isInitialized)
            {
                RTC4Wrap.stop_execution();
            }
        }

        public void Dispose()
        {
            Stop();
        }
    }
}