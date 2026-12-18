/*
 * maze_run.c — 앱: 메뉴, 보정, 미로 주행 (탐색 → 복귀 → 최단주행)
 *
 * 칸 하나마다 하는 일 (탐색·복귀):
 *   1) 멈추고 SETTLE_MS 기다림
 *   2) 초음파 3개 새 값 2번씩 평균 → 벽 판정 (WALL_MM 보다 가까우면 벽)
 *   3) 앞벽이 있으면 앞벽까지 거리를 FRONT_STOP_MM 으로 맞춤 (앞뒤 오차 없애기)
 *   4) MazeApp_Step(앞, 왼, 오) → 플러드필이 다음 동작 결정 (동점이면 앞 > 오 > 왼 > 뒤)
 *   5) 회전 (오 -90 / 왼 +90 / 뒤 180) → 한 칸 전진 (옆벽 보고 가운데)
 *      회전은 몸통 가운데 기준: 앞으로 PIVOT_FWD_MM → 제자리 회전 → (뒤로 PIVOT_FWD_MM + 한 칸 전진 = 한 번에)
 *      앞벽이 있으면 앞으로 가는 거리를 앞 센서 값 - TURN_FRONT_CLEAR_MM 까지로 줄임 (모서리가 벽 긁지 않게)
 * 최단주행: 벽을 안 읽고, 이어진 직진 칸을 한 번에 빠르게 달림
 *
 * 주행 로그 (dev): RUN MAZE 한 번 = 플래시 로그에 "#BEGIN maze_run" 블록 하나 (UART 로는 안 나감).
 *   동작 하나 끝날 때마다 CSV 한 줄 → 측정 메뉴 LOG DUMP 로 꺼냄. 가득 차면 기록만 멈추고 주행은 계속
 */
#include "maze_run.h"
#include "drv.h"
#include "motion.h"
#include "maze_app.h"
#include "robot_cfg.h"
#include "measure.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

static const char *menu[] = {
    "RUN MAZE", "SENSOR VIEW", "CAL PUSH 25cm", "CAL TURN 4x90",
    "CAL 1 CELL", "MAZE BY HAND", "MOTOR TEST", "MEASURE",
};
#define N_MENU (int)(sizeof menu / sizeof menu[0])
static int sel;

static const char *act_name[] = { "FWD", "RIGHT", "BACK", "LEFT", "STOP", "STUCK" };
static const char *act_name_short(MazeRel a) { return act_name[a]; }
static const char dirc[4] = { 'N', 'E', 'S', 'W' };

enum { OK = 0, USER_STOP = -1, MOTION_ERR = -2 };

/* ================= 주행 로그 (플래시) ================= */
static struct {
    uint16_t step;
    uint32_t t0;
    const char *phase;               // 동작 정할 때 단계 이름
    uint8_t  x, y, heading;          // 동작 전 칸/방향
    int      f, l, r;                // 센서 mm (최단주행은 -1)
    uint8_t  walls;                  // 벽 F=4 L=2 R=1
    int      fwd;                    // 회전 전에 실제로 앞으로 간 mm (회전 없으면 -1)
    int      turn_deg;               // 회전 각도 (+ 왼쪽, 없으면 0)
    int32_t  turn_l, turn_r;         // 회전하는 동안만 바퀴 틱
    uint16_t turns, errors;
    const char *result;
    uint8_t  open, odo_ok;                    // 블록 열려 있음 (아직 #END 안 씀)
    uint8_t  tx, ty, th;              // 동작 끝난 칸/방향
    uint32_t t_explore;               // 탐색+복귀 끝난 시각 (ms, 시작 기준)
} lg;

/* 주행 중 기록 (RAM 버퍼, 플래시는 멈춘 뒤/끝난 뒤 씀)
 *  - 제어 주기(2 ms)마다: 오차 통계 + 엔코더 추측항법(odometry)으로 바퀴축 가운데 위치 x, y, 방향
 *  - 100 ms 마다 한 줄: 시간, 단계, 위치/방향, 초음파 F/L/R(필터 값), 오차, duty
 *  위치는 "추정값": 바퀴가 미끄러지면 오차가 쌓임. 초음파(센서당 180 ms 갱신)로 PC 에서 보정해 봄 */
#define TR_EVERY 50                      // 2 ms x 50 = 100 ms  (버퍼 24000 / 12칸 = 2000줄 = 200초)
#define TR_COLS  12
static struct {
    int16_t *buf; int cap, n; uint8_t div, full;
    float   emax, esq; uint32_t ecnt;    // |오차| 최대, 제곱합, 개수 (양쪽 바퀴)
    float   x, y, th;                    // 바퀴축 가운데 (mm, 미로 좌표: 출발 칸 왼아래 모서리 = 0,0, 북 = +y), 방향 rad (북 = π/2)
    int32_t el, er;                      // 지난 엔코더
} tr;
static int16_t clip16(float x) { return (int16_t)(x > 32767.f ? 32767 : (x < -32768.f ? -32768 : x)); }
static void odo_reset(void)              // 출발: 몸통 가운데가 출발 칸 가운데, 북쪽
{
    tr.th = 1.5707963f;
    tr.x = CELL_MM / 2.0f;
    tr.y = CELL_MM / 2.0f - PIVOT_FWD_MM;
    tr.el = Encoder_L(); tr.er = Encoder_R();
}
static void trace_probe(const MotionSample *s)      // 1 ms 인터럽트 안 (제어 계산 직후)
{
    // 추측항법: 바퀴 이동 → 앞으로 ds, 회전 dth
    int32_t el = Encoder_L(), er = Encoder_R();
    float dl = (el - tr.el) / ENC_COUNTS_PER_MM, dr = (er - tr.er) / ENC_COUNTS_PER_MM;
    tr.el = el; tr.er = er;
    float ds = (dl + dr) * 0.5f, dth = (dr - dl) / TRACK_MM;
    float tm = tr.th + dth * 0.5f;
    tr.x += ds * cosf(tm); tr.y += ds * sinf(tm); tr.th += dth;

    for (int w = 0; w < 2; w++) {
        float e = s->ref[w] - s->pos[w];
        float a = e < 0 ? -e : e;
        if (a > tr.emax) tr.emax = a;
        tr.esq += e * e; tr.ecnt++;
    }
    if (++tr.div < TR_EVERY) return;
    tr.div = 0;
    if (tr.n + TR_COLS > tr.cap) { tr.full = 1; return; }
    int16_t *p = tr.buf + tr.n;
    p[0]  = clip16((Board_Ms() - lg.t0) / 10.0f);
    p[1]  = (int16_t)lg.step;
    p[2]  = clip16(tr.x);
    p[3]  = clip16(tr.y);
    p[4]  = clip16(tr.th * 572.957795f);          // 도 x10 (북 = 900), 감기지 않게 그대로
    p[5]  = (int16_t)Sonar_Mm(SONAR_F);
    p[6]  = (int16_t)Sonar_Mm(SONAR_L);
    p[7]  = (int16_t)Sonar_Mm(SONAR_R);
    p[8]  = clip16((s->ref[0] - s->pos[0]) * 10.0f);
    p[9]  = clip16((s->ref[1] - s->pos[1]) * 10.0f);
    p[10] = (int16_t)s->duty[0];
    p[11] = (int16_t)s->duty[1];
    tr.n += TR_COLS;
}

static void mlog(const char *fmt, ...)
{
    char b[400];
    va_list ap; va_start(ap, fmt);
    vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    FlashLog_Write(b);
}

// 동작 하나 기록 (로봇이 멈춘 뒤 부름)
static void mlog_row(MazeRel a, int cells, int32_t el, int32_t er, uint32_t ms, int res)
{
    static const char *rn[] = { "ok", "stopped", "motion_error" };
    mlog("%u,%s,%lu,%u,%u,%c,%d,%d,%d,%u,%s,%d,%d,%d,%ld,%ld,%ld,%ld,%lu,%u,%u,%c,%s\r\n",
         lg.step++, lg.phase, (unsigned long)(Board_Ms() - lg.t0), lg.x, lg.y, "NESW"[lg.heading & 3],
         lg.f, lg.l, lg.r, lg.walls, a <= REL_STUCK ? act_name_short(a) : "?", cells,
         lg.turn_deg, lg.fwd, (long)lg.turn_l, (long)lg.turn_r,
         (long)el, (long)er, (unsigned long)ms, lg.tx, lg.ty, "NESW"[lg.th & 3],
         rn[res == OK ? 0 : (res == USER_STOP ? 1 : 2)]);
}

/* ================= 공통 도우미 ================= */
static int pause_ms(uint32_t ms)                 // 기다리는 동안 버튼 → 정지
{
    uint32_t t0 = Board_Ms();
    while (Board_Ms() - t0 < ms)
        if (Button_Get() != BTN_NONE) { Motion_Abort(); return USER_STOP; }
    return OK;
}

static int wait_motion(void)
{
    while (Motion_Busy())
        if (Button_Get() != BTN_NONE) { Motion_Abort(); return USER_STOP; }
    return Motion_Error() ? MOTION_ERR : OK;
}

// 초음파 3개 각각 새 값 n개 평균 (응답 없음 = 멀다 = 2000 mm)
static int read_sonar(int mm[3], int n)
{
    uint32_t seq[3]; int sum[3] = { 0 }, got[3] = { 0 };
    for (int i = 0; i < 3; i++) seq[i] = Sonar_Seq(i);
    while (got[0] < n || got[1] < n || got[2] < n) {
        if (Button_Get() != BTN_NONE) return USER_STOP;
        for (int i = 0; i < 3; i++) {
            if (got[i] >= n || Sonar_Seq(i) == seq[i]) continue;
            seq[i] = Sonar_Seq(i);
            int v = Sonar_Mm(i);
            sum[i] += (v < 0) ? 2000 : v;
            got[i]++;
        }
    }
    for (int i = 0; i < 3; i++) mm[i] = sum[i] / n;
    return OK;
}

// 앞벽까지 거리를 FRONT_STOP_MM 으로
static int align_front(int front_mm)
{
    if (front_mm >= WALL_MM) return OK;
    float d = (float)(front_mm - FRONT_STOP_MM);
    if (d > FRONT_ALIGN_MAX)  d = FRONT_ALIGN_MAX;
    if (d < -FRONT_ALIGN_MAX) d = -FRONT_ALIGN_MAX;
    if (d > -4 && d < 4) return OK;
    Motion_Forward(d, V_ALIGN, 0);
    return wait_motion();
}

// 회전 전에 앞으로 갈 거리 (mm). 기본 PIVOT_FWD_MM (몸통 가운데까지)
// 앞벽이 있으면 앞 센서 값을 보고 줄임: 돌 때 앞 모서리가 앞벽을 긁지 않게 TURN_FRONT_CLEAR_MM 남김
static int turn_fwd_mm(float *fwd)
{
    int mm[3], r;
    *fwd = PIVOT_FWD_MM;
    if ((r = read_sonar(mm, 1)) != OK) return r;                // 멈춘 뒤 새 값으로
    int f = mm[SONAR_F];
    if (f > 0 && f < WALL_MM) {                                 // 앞벽 있음 → 줄임
        float x = (float)f - TURN_FRONT_CLEAR_MM;
        if (x < 0) x = 0;
        if (x < *fwd) *fwd = x;
    }
    printf("turn: F %d mm -> fwd %d mm\r\n", f, (int)*fwd);
    return OK;
}
// 몸통 가운데 기준 회전의 앞 두 단계: 앞으로 (보통 PIVOT_FWD_MM) → 제자리 회전
// 실제로 간 거리를 *fwd 에 돌려줌 (앞벽 때문에 줄었을 수 있음)
static int turn_body_start(float deg, float *fwd)
{
    int r;
    if ((r = turn_fwd_mm(fwd)) != OK) return r;
    lg.fwd = (int)*fwd;
    lg.turns++;
    if (*fwd > 1.0f) {
        Motion_Forward(*fwd, V_ALIGN, 0);
        if ((r = wait_motion()) != OK) return r;
    }
    int32_t l0 = Encoder_L(), r0 = Encoder_R();
    Motion_Turn(deg, V_TURN);
    r = wait_motion();
    lg.turn_deg = (int)deg; lg.turn_l = Encoder_L() - l0; lg.turn_r = Encoder_R() - r0;
    if (r != OK) return r;
    return pause_ms(80);
}

// 몸통 가운데를 중심으로 deg 만큼 회전 (+ 왼쪽). 끝나면 바퀴축은 처음 자리 (CAL TURN 용)
static int turn_body(float deg)
{
    float fwd;
    int r = turn_body_start(deg, &fwd);
    if (r != OK) return r;
    if (fwd > 1.0f) { Motion_Forward(-fwd, V_ALIGN, 0); return wait_motion(); }
    return OK;
}

// 동작 실행: (몸통 가운데 기준) 회전 → cells 칸 전진
// 다음 전진 거리 = 몸통 가운데가 다음 칸 가운데에 오도록
//   90°: 몸통 가운데가 새 방향으로 PIVOT_FWD_MM 앞에 있음 → cells 칸 - PIVOT_FWD_MM
//        (앞으로 덜 간 만큼은 옆으로 비껴 있음 → 옆벽 따라가며 맞춤)
//   180°: 덜 간 만큼 뒤에 있음 → cells 칸 - (2·PIVOT_FWD_MM - fwd)
static int do_move_inner(MazeRel a, int cells, float v);
static int do_move(MazeRel a, int cells, float v)
{
    int32_t l0 = Encoder_L(), r0 = Encoder_R();
    uint32_t t0 = Board_Ms();
    lg.fwd = -1; lg.turn_deg = 0; lg.turn_l = lg.turn_r = 0;
    int r = do_move_inner(a, cells, v);
    if (r == MOTION_ERR) lg.errors++;
    Motor_Off();                                  // 멈춘 뒤에 플래시 기록 (주행 중 CPU 안 멈추게)
    mlog_row(a, cells, Encoder_L() - l0, Encoder_R() - r0, Board_Ms() - t0, r);
    return r;
}
static int do_move_inner(MazeRel a, int cells, float v)
{
    int r;
    float dist = cells * CELL_MM;
    if (a != REL_FRONT) {
        float deg = (a == REL_RIGHT) ? -90.0f : (a == REL_LEFT) ? 90.0f : 180.0f;
        float fwd;
        if ((r = turn_body_start(deg, &fwd)) != OK) return r;
        dist -= (a == REL_BACK) ? (2.0f * PIVOT_FWD_MM - fwd) : PIVOT_FWD_MM;
    }
    Motion_Forward(dist, v, 1);
    return wait_motion();
}

static void print_map(void)
{
    for (int y = MAZE_H - 1; y >= 0; y--) {
        for (int x = 0; x < MAZE_W; x++) {
            int k = (maze.known[x][y] >> DIR_N) & 1, w = (maze.wall[x][y] >> DIR_N) & 1;
            printf("+%s", k ? (w ? "---" : "   ") : " . ");
        }
        printf("+\r\n");
        for (int x = 0; x < MAZE_W; x++) {
            int k = (maze.known[x][y] >> DIR_W) & 1, w = (maze.wall[x][y] >> DIR_W) & 1;
            char c = (x == mapp.x && y == mapp.y) ? "^>v<"[mapp.heading] : (maze.visited[x][y] ? 'o' : ' ');
            printf("%c %c ", k ? (w ? '|' : ' ') : ':', c);
        }
        printf("|\r\n");
    }
    for (int x = 0; x < MAZE_W; x++) printf("+---");
    printf("+\r\n");
}

static void show_pose(const char *line2)
{
    Lcd_Line(0, "%-7s(%d,%d)%c", MazeApp_PhaseName(mapp.phase), mapp.x, mapp.y, dirc[mapp.heading]);
    Lcd_Line(1, "%s", line2);
}

static void lg_finish(const char *part);
static const char *lg_part;
// 정지/에러 화면 → 버튼 누르면 메뉴로
static void stop_screen(int why)
{
    Motor_Off();
    lg.result = (why == USER_STOP) ? "stopped" : (why == MOTION_ERR) ? "motion_error" : "stuck";
    if (why == USER_STOP) { Lcd_Line(1, "STOPPED (btn)"); printf("Stopped by button\r\n"); }
    else if (why == MOTION_ERR) {
        Lcd_Line(1, "MOTION ERR");
        printf("Motion error: wheel could not follow (hit wall? motor dir? battery?) -> MOTOR TEST menu\r\n");
    }
    lg_finish(lg_part);
    print_map();
    Button_Clear();
    while (Button_Get() == BTN_NONE) {}
}

/* ================= 미로 주행 ================= */
static int fast_run(void)
{
    MazeApp_StartFast();
    printf("FAST RUN\r\n");
    uint8_t sx = mapp.x, sy = mapp.y, sh = mapp.heading;   // 다음 동작 시작 칸/방향 (기록용)
    MazeRel pending = MazeApp_Step(0, 0, 0);       // 최단주행은 벽을 안 읽음
    while (pending <= REL_LEFT) {
        MazeRel a = pending;
        int n = 1;
        lg.x = sx; lg.y = sy; lg.heading = sh;
        for (;;) {                                  // 이어지는 직진은 한 번에
            uint8_t bx = mapp.x, by = mapp.y, bh = mapp.heading;
            MazeRel b = MazeApp_Step(0, 0, 0);
            if (b == REL_FRONT) n++;
            else { pending = b; lg.tx = bx; lg.ty = by; lg.th = bh; sx = bx; sy = by; sh = bh; break; }
        }
        printf("  %s + %d cell(s)\r\n", act_name[a], n);
        Lcd_Line(1, "%s +%d", act_name[a], n);
        lg.phase = "fast";
        lg.f = lg.l = lg.r = -1; lg.walls = 0;
        int r = do_move(a, n, V_FAST);
        if (r != OK) return r;
        int mm[3];
        if ((r = pause_ms(SETTLE_MS)) != OK) return r;
        if ((r = read_sonar(mm, 1)) != OK) return r;
        if ((r = align_front(mm[SONAR_F])) != OK) return r;
    }
    return pending == REL_STOP ? OK : MOTION_ERR;
}

static void run_maze_inner(void);

// 블록 시작 (part = "explore" 탐색+복귀 / "fast" 최단주행). 주행 기록 버퍼·통계도 새로
static void lg_begin(const char *part)
{
    lg.open = 1; lg.turns = 0; lg.errors = 0; lg.result = "?";
    mlog("#BEGIN maze_run\r\n#part=%s\r\n#ms=%lu\r\n#goal_x=%d\r\n#goal_y=%d\r\n#enc_counts_per_mm_x100=%d\r\n#track_mm_x10=%d\r\n",
         part, (unsigned long)lg.t0, GOAL_X, GOAL_Y, (int)(ENC_COUNTS_PER_MM * 100), (int)(TRACK_MM * 10));
    mlog("#pivot_fwd_mm_x10=%d\r\n#turn_front_clear_mm=%d\r\n#front_stop_mm=%d\r\n#wall_mm=%d\r\n#v_explore=%d\r\n#v_fast=%d\r\n",
         (int)(PIVOT_FWD_MM * 10), (int)TURN_FRONT_CLEAR_MM, FRONT_STOP_MM, WALL_MM, (int)V_EXPLORE, (int)V_FAST);
    mlog("step,phase,t_ms,x,y,heading,f_mm,l_mm,r_mm,walls_flr,action,cells,turn_deg,turn_fwd_mm,turn_enc_l,turn_enc_r,enc_l,enc_r,move_ms,to_x,to_y,to_heading,result\r\n");
    float ox = tr.x, oy = tr.y, oth = tr.th;          // 위치는 이어감 (탐색 → 최단)
    memset(&tr, 0, sizeof tr);
    tr.buf = Measure_Buffer(&tr.cap);
    if (lg.odo_ok) { tr.x = ox; tr.y = oy; tr.th = oth; tr.el = Encoder_L(); tr.er = Encoder_R(); }
    else           { odo_reset(); lg.odo_ok = 1; }
    Board_IsrStatsReset(); Motion_CtrlStatsReset();
    Motion_SetProbe(trace_probe);
}

// 블록 끝: 요약 + 벽 지도 + 제어 기록. 버튼 기다리기 "전에" 부름 (그 화면에서 전원 꺼도 남게)
static void lg_finish(const char *part)
{
    if (!lg.open) return;
    lg.open = 0;
    Motion_SetProbe(0);
    Motor_Off();
    uint32_t total = Board_Ms() - lg.t0;
    LoopStats is, cs;
    Board_IsrStats(&is); Motion_CtrlStats(&cs);
    float erms = tr.ecnt ? sqrtf(tr.esq / tr.ecnt) : 0;
    mlog("#isr_avg_ns=%lu\r\n#isr_max_ns=%lu\r\n#ctrl_avg_ns=%lu\r\n#ctrl_max_ns=%lu\r\n#err_max_mm_x10=%d\r\n#err_rms_mm_x10=%d\r\n",
         (unsigned long)(is.n ? is.sum_cyc * 10 / is.n : 0), (unsigned long)(is.max_cyc * 10),
         (unsigned long)(cs.n ? cs.sum_cyc * 10 / cs.n : 0), (unsigned long)(cs.max_cyc * 10),
         (int)(tr.emax * 10), (int)(erms * 10));
    mlog("#result=%s\r\n#total_ms=%lu\r\n#explore_return_ms=%lu\r\n#explore_cells=%u\r\n#return_cells=%u\r\n"
         "#fast_cells=%u\r\n#rounds=%u\r\n#turns=%u\r\n#motion_errors=%u\r\n#side_center_mm=%d\r\n#END\r\n",
         lg.result, (unsigned long)total, (unsigned long)lg.t_explore, mapp.moves[0], mapp.moves[1],
         mapp.moves[2], mapp.round, lg.turns, lg.errors, Motion_SideCenter());

    // 벽 지도 (로봇이 알아낸 대로). 1 = 벽, known 0 이면 그 방향은 못 봄
    mlog("#BEGIN maze_map\r\n#part=%s\r\n#ms=%lu\r\n#goal_x=%d\r\n#goal_y=%d\r\nx,y,wall_n,wall_e,wall_s,wall_w,known_n,known_e,known_s,known_w,visited\r\n",
         part, (unsigned long)lg.t0, GOAL_X, GOAL_Y);
    for (int y = 0; y < MAZE_H; y++)
        for (int x = 0; x < MAZE_W; x++) {
            uint8_t w = maze.wall[x][y], k = maze.known[x][y];
            mlog("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n", x, y,
                 (w >> DIR_N) & 1, (w >> DIR_E) & 1, (w >> DIR_S) & 1, (w >> DIR_W) & 1,
                 (k >> DIR_N) & 1, (k >> DIR_E) & 1, (k >> DIR_S) & 1, (k >> DIR_W) & 1, maze.visited[x][y] ? 1 : 0);
        }
    mlog("#END\r\n");

    // 제어 기록 (50 ms 마다): 바퀴 위치 오차, duty
    mlog("#BEGIN maze_trace\r\n#part=%s\r\n#ms=%lu\r\n#period_ms=%d\r\n#truncated=%d\r\n#cell_mm=%d\r\n#pivot_fwd_mm_x10=%d\r\n"
         "#side_use_mm=%d\r\n#side_center_mm=%d\r\n#wall_mm=%d\r\n"
         "t_ms,step,x_mm,y_mm,heading_x10,f_mm,l_mm,r_mm,err_l_x10,err_r_x10,duty_l,duty_r\r\n",
         part, (unsigned long)lg.t0, TR_EVERY * CTRL_DT_MS, tr.full, (int)CELL_MM, (int)(PIVOT_FWD_MM * 10),
         SIDE_USE_MM, Motion_SideCenter(), WALL_MM);
    for (int i = 0; i + TR_COLS <= tr.n; i += TR_COLS) {
        int16_t *p = tr.buf + i;
        mlog("%ld,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n", (long)p[0] * 10, p[1], p[2], p[3], p[4],
             p[5], p[6], p[7], p[8], p[9], p[10], p[11]);
    }
    mlog("#END\r\n");
    if (FlashLog_Full()) { Lcd_Line(1, "LOG FULL"); printf("#LOG FULL\r\n"); }
}

static const char *lg_part = "explore";
static void run_maze(void)
{
    memset(&lg, 0, sizeof lg);
    memset(&tr, 0, sizeof tr);
    lg.t0 = Board_Ms(); lg.phase = "?";
    if (FlashLog_Full()) printf("(flash log full: this run is not saved. MEASURE > LOG CLEAR)\r\n");
    lg_part = "explore";
    lg_begin(lg_part);
    run_maze_inner();
    lg_finish(lg_part);
}

static void run_maze_inner(void)
{
    int r, mm[3];
    MazeApp_Init(GOAL_X, GOAL_Y);
    Lcd_Line(0, "RUN goal (%d,%d)", GOAL_X, GOAL_Y);
    Lcd_Line(1, "hands off 2s");
    printf("\r\n=== RUN MAZE: start (0,0) facing N, goal (%d,%d) ===\r\n", GOAL_X, GOAL_Y);
    if ((r = pause_ms(2000)) != OK) { stop_screen(r); return; }

    // 출발 칸에서 옆 센서 가운데 거리 자동 보정 (양옆 벽이 있을 때)
    if ((r = read_sonar(mm, 2)) != OK) { stop_screen(r); return; }
    if (mm[SONAR_L] < WALL_MM && mm[SONAR_R] < WALL_MM) {
        Motion_SetSideCenter((mm[SONAR_L] + mm[SONAR_R]) / 2);
        printf("Side centre = %d mm (from start cell)\r\n", Motion_SideCenter());
    }

    for (;;) {
        if (mapp.phase == PH_WAIT_FAST) {
            Motor_Off();
            print_map();
            printf("Explore done: rounds %d, %d + %d cells. Short press = FAST, long = menu\r\n",
                   mapp.round, mapp.moves[0], mapp.moves[1]);
            show_pose("press=FAST RUN");
            lg.result = "explore_done";
            lg.t_explore = Board_Ms() - lg.t0;
            lg_finish(lg_part);                     // 여기서 전원 꺼도 탐색 기록은 남음
            Button_Clear();
            BtnEvent e;
            while ((e = Button_Get()) == BTN_NONE) {}
            if (e == BTN_LONG) return;
            lg_part = "fast";
            lg_begin(lg_part);
            Lcd_Line(1, "FAST in 2s");
            if ((r = pause_ms(2000)) != OK) { stop_screen(r); return; }
            r = fast_run();
            if (r != OK) { stop_screen(r); return; }
            Motor_Off();
            show_pose("");
            Lcd_Line(1, "GOAL! fast %d", mapp.moves[2]);
            printf("GOAL! fast run %d cells\r\n", mapp.moves[2]);
            lg.result = "goal";
            lg_finish(lg_part);
            print_map();
            Button_Clear();
            while (Button_Get() == BTN_NONE) {}
            return;
        }

        // 1) 멈춤 → 2) 벽 읽기 → 3) 앞벽 맞춤
        if ((r = pause_ms(SETTLE_MS)) != OK) { stop_screen(r); return; }
        if ((r = read_sonar(mm, 2)) != OK) { stop_screen(r); return; }
        uint8_t f = mm[SONAR_F] < WALL_MM, l = mm[SONAR_L] < WALL_MM, rr = mm[SONAR_R] < WALL_MM;
        if (f && (r = align_front(mm[SONAR_F])) != OK) { stop_screen(r); return; }

        // 4) 두뇌에 묻기
        uint8_t px = mapp.x, py = mapp.y;
        lg.x = px; lg.y = py; lg.heading = mapp.heading;
        lg.f = mm[0]; lg.l = mm[1]; lg.r = mm[2]; lg.walls = (uint8_t)(f << 2 | l << 1 | rr);
        MazeRel a = MazeApp_Step(f, l, rr);
        printf("(%d,%d) F=%d L=%d R=%d mm -> wall F%d L%d R%d -> %s [%s]\r\n",
               px, py, mm[0], mm[1], mm[2], f, l, rr, act_name[a], MazeApp_PhaseName(mapp.phase));
        if (a == REL_STUCK) {
            show_pose("STUCK: wall err");
            printf("No path with known walls -> a wall was misread. Check WALL_MM / sensors\r\n");
            stop_screen(OK);
            return;
        }
        if (a == REL_STOP) continue;                 // 탐색 끝 → 위에서 WAIT_FAST 처리

        // 5) 실행
        lg.phase = MazeApp_PhaseName(mapp.phase);
        lg.tx = mapp.x; lg.ty = mapp.y; lg.th = mapp.heading;   // Step 이 이미 다음 칸으로 바꿔 둠
        show_pose(act_name[a]);
        if ((r = do_move(a, 1, V_EXPLORE)) != OK) { stop_screen(r); return; }
    }
}

/* ================= 보정 / 시험 메뉴 ================= */
static void sensor_view(void)
{
    Button_Clear();
    while (Button_Get() == BTN_NONE) {
        int f = Sonar_Mm(SONAR_F), l = Sonar_Mm(SONAR_L), r = Sonar_Mm(SONAR_R);
        Lcd_Line(0, "SONAR mm F %4d", f);      // 16칸 안에 들어가게 두 줄로 나눔
        Lcd_Line(1, "L %4d   R %4d", l, r);
        printf("mm F=%d L=%d R=%d   enc L=%ld R=%ld\r\n", f, l, r, (long)Encoder_L(), (long)Encoder_R());
        Board_DelayMs(200);
    }
}

static void cal_push(void)
{
    int32_t l0 = Encoder_L(), r0 = Encoder_R();
    printf("Push the robot exactly 250 mm along a ruler, then press B1\r\n");
    Button_Clear();
    while (Button_Get() == BTN_NONE) {
        int32_t dl = Encoder_L() - l0, dr = Encoder_R() - r0;
        Lcd_Line(0, "L%6ld R%6ld", (long)dl, (long)dr);
        long c100 = (long)((dl + dr) * 50 / (long)CELL_MM);       // cnt/mm x100 (printf 실수 없이)
        long a100 = c100 < 0 ? -c100 : c100;
        Lcd_Line(1, "cnt/mm %s%ld.%02ld", c100 < 0 ? "-" : "", a100 / 100, a100 % 100);
        Board_DelayMs(150);
    }
    int32_t dl = Encoder_L() - l0, dr = Encoder_R() - r0;
    long c100 = (long)((dl + dr) * 50 / (long)CELL_MM);
    long a100 = c100 < 0 ? -c100 : c100;
    printf("L=%ld R=%ld -> #define ENC_COUNTS_PER_MM %s%ld.%02ldf  (L/R differ by %ld)\r\n",
           (long)dl, (long)dr, c100 < 0 ? "-" : "", a100 / 100, a100 % 100, (long)(dl - dr));
    if (dl < 0 || dr < 0) printf("!! negative count: encoder sign wrong (ENC_R_SIGN or swap C1/C2)\r\n");
}

static void cal_turn(void)
{
    Lcd_Line(1, "turn in 2s");
    if (pause_ms(2000) != OK) return;
    for (int i = 0; i < 4; i++) {
        Lcd_Line(1, "right 90 #%d", i + 1);
        int r = turn_body(-90);                  // 몸통 가운데 기준 (몸통이 제자리에서 돎)
        if (r != OK) { stop_screen(r); return; }
        if (pause_ms(500) != OK) return;
    }
    Lcd_Line(1, "same dir? see cfg");
    printf("4x90 done. Under-turned -> raise TRACK_MM, over-turned -> lower it\r\n");
    Button_Clear(); while (Button_Get() == BTN_NONE) {}
}

static void cal_cell(void)
{
    Lcd_Line(1, "1 cell in 2s");
    if (pause_ms(2000) != OK) return;
    Motion_Forward(CELL_MM, V_EXPLORE, 0);
    int r = wait_motion();
    if (r != OK) { stop_screen(r); return; }
    Lcd_Line(1, "enc %d mm", (int)Motion_Done_mm());
    printf("1 cell: encoders say %d mm. Measure the real distance with a ruler\r\n", (int)Motion_Done_mm());
    Button_Clear(); while (Button_Get() == BTN_NONE) {}
}

// 로봇을 손으로 옮기며 두뇌만 시험 (모터 안 씀). 짧게 = 한 칸, 길게 = 메뉴
static void maze_by_hand(void)
{
    MazeApp_Init(GOAL_X, GOAL_Y);
    show_pose("put at S, press");
    for (;;) {
        BtnEvent e;
        while ((e = Button_Get()) == BTN_NONE) {}
        if (e == BTN_LONG) return;
        if (mapp.phase == PH_WAIT_FAST) MazeApp_StartFast();
        else if (mapp.phase == PH_DONE || mapp.phase == PH_ERROR) { MazeApp_Init(GOAL_X, GOAL_Y); show_pose("put at S, press"); continue; }
        int mm[3];
        if (mapp.phase != PH_FAST) { if (read_sonar(mm, 2) != OK) return; }   // 읽는 중 버튼 = 메뉴로
        else mm[0] = mm[1] = mm[2] = 2000;
        uint8_t f = mm[0] < WALL_MM, l = mm[1] < WALL_MM, r = mm[2] < WALL_MM;
        MazeRel a = MazeApp_Step(f, l, r);
        printf("F=%d L=%d R=%d -> %s [%s]\r\n", mm[0], mm[1], mm[2], act_name[a], MazeApp_PhaseName(mapp.phase));
        if (a == REL_STOP && mapp.phase == PH_WAIT_FAST) show_pose("WAIT: press=FAST");
        else if (a == REL_STOP) show_pose("GOAL!");
        else if (a == REL_STUCK) show_pose("STUCK: wall err");
        else show_pose(act_name[a]);
        print_map();
    }
}

// 바퀴 띄우고: 왼바퀴만, 오른바퀴만 앞으로 → 엔코더로 배선 확인
static void motor_test(void)
{
    Lcd_Line(1, "LIFT wheels! 2s");
    if (pause_ms(2000) != OK) return;
    int32_t d[2][2];
    for (int w = 0; w < 2; w++) {
        int32_t l0 = Encoder_L(), r0 = Encoder_R();
        Lcd_Line(1, w ? "RIGHT fwd" : "LEFT fwd");
        Motor_Set(w ? 0 : 600, w ? 600 : 0);   // 60 % (예전 부품 테스트와 같은 세기)
        Board_DelayMs(1000);
        Motor_Off();
        Board_DelayMs(300);
        d[w][0] = Encoder_L() - l0; d[w][1] = Encoder_R() - r0;
        printf("%s fwd: encL %+ld encR %+ld\r\n", w ? "RIGHT" : "LEFT", (long)d[w][0], (long)d[w][1]);
    }
    const char *msg = "OK";
    long al = d[0][0] < 0 ? -d[0][0] : d[0][0], bl = d[0][1] < 0 ? -d[0][1] : d[0][1];
    if (al < 20 && bl < 20)          msg = "no move: battery?";
    else if (bl > al)                msg = "swap MOTOR_L/R_CH";
    else if (d[0][0] < 0)            msg = "MOTOR_L_SIGN -1";
    else if (d[1][1] < 0)            msg = "MOTOR_R_SIGN -1";
    Lcd_Line(1, "%s", msg);
    printf("Result: %s (robot_cfg.h)\r\n", msg);
    Button_Clear(); while (Button_Get() == BTN_NONE) {}
}

/* ================= 메뉴 ================= */
static void show_menu(void)
{
    Lcd_Clear();
    Lcd_Line(0, ">%s", menu[sel]);
    Lcd_Line(1, "short=next L=go");      // 16칸 안
}

void MazeRun_Init(void)
{
    Board_Init();
    Motion_Init();
    printf("\r\n\r\nMZ-S maze robot. B1 short = next menu, long = start\r\n");
    show_menu();
}

void MazeRun_Loop(void)
{
    BtnEvent e = Button_Get();
    if (e == BTN_SHORT) { sel = (sel + 1) % N_MENU; show_menu(); }
    if (e != BTN_LONG) return;
    Lcd_Clear();
    Lcd_Line(0, "%s", menu[sel]);
    printf("\r\n== %s ==\r\n", menu[sel]);
    switch (sel) {
    case 0: run_maze();     break;
    case 1: sensor_view();  break;
    case 2: cal_push();     break;
    case 3: cal_turn();     break;
    case 4: cal_cell();     break;
    case 5: maze_by_hand(); break;
    case 6: motor_test();   break;
    case 7: Measure_Menu(); break;          // 측정 모드 (dev)
    }
    Motor_Off();
    Button_Clear();
    show_menu();
}
