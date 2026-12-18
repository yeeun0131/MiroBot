/*
 * motion.c — 2층 동작 제어. drv.h 함수만 씀 (HAL 직접 안 씀)
 */
#include "motion.h"
#include "drv.h"
#include "robot_cfg.h"
#include <math.h>
#include <string.h>
#include "main.h"                    // __disable_irq (측정 통계 복사할 때만)

#define DT  (CTRL_DT_MS / 1000.0f)

static struct {
    volatile uint8_t active, error;
    float   dist, vmax, s, v;        // 프로파일: 총 거리, 최고속도, 지금 목표 위치/속도
    int8_t  sl, sr;                  // 바퀴 방향 (전진 +1,+1 / 왼회전 -1,+1)
    uint8_t follow;                  // 옆벽 따라 가운데 맞추기
    float   corr_v, corr_s;          // 좌우 속도차 (mm/s), 누적 위치차 (mm)
    int32_t l0, r0;                  // 시작 엔코더
    float   pl_prev, pr_prev;
    uint16_t settle;                 // 프로파일 끝난 뒤 머문 시간 (ms)
    uint32_t seq_l, seq_r;           // 옆 초음파 새 값 확인용
    float   e_prev; uint32_t e_prev_ms;
    float   done_mm;
} m;

static uint8_t tick_div;
static int side_center = SIDE_CENTER_MM;

// 게인 (기본 = robot_cfg.h). 측정 모드에서 FF/P/PD 비교할 때만 바뀜
static float g_kff = KFF_V, g_kp = KP_POS, g_kd = KD_POS;
static int   g_dmin = DUTY_MIN;
static void (*volatile probe)(const MotionSample *s);
static LoopStats ctrl_st;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// 바퀴 하나: 목표 위치/속도 → duty
static int wheel_duty(float ref, float vref, float pos, float vel)
{
    float e = ref - pos;
    float u = g_kff * vref + g_kp * e + g_kd * (vref - vel);
    // 정지 마찰 넘기기용 바닥값 DUTY_MIN
    //  - 움직이는 중: 가야 할 방향(vref)으로 밀 때만 더함. 바퀴가 앞서 있으면 힘만 빼고 거꾸로 차지 않음
    //  - 멈춘 뒤: 오차가 2 mm 넘을 때만 그 방향으로 더함 (끝에서 앞뒤로 떨지 않게)
    //    (u == 0 은 P/D 게인을 0으로 둔 측정 실험에서만 생김 → 아무 방향으로도 밀지 않음)
    if (fabsf(vref) > 1.0f) {
        if (u * vref > 0) u += (vref > 0) ? g_dmin : -g_dmin;
    } else if (fabsf(e) > 2.0f && u != 0.0f) {
        u += (u > 0) ? g_dmin : -g_dmin;
    }
    return (int)clampf(u, -DUTY_MAX, DUTY_MAX);
}

// 옆벽 → 통로 가운데에서 오른쪽으로 벗어난 양 (mm). 벽이 없으면 0, 쓸 값 없으면 *ok = 0
static float lateral_error(uint8_t *ok)
{
    int l = Sonar_Mm(SONAR_L), r = Sonar_Mm(SONAR_R);
    uint8_t hl = l > 0 && l < SIDE_USE_MM, hr = r > 0 && r < SIDE_USE_MM;
    *ok = 1;
    if (hl && hr) return (l - r) * 0.5f;
    if (hl)       return (float)(l - side_center);
    if (hr)       return (float)(side_center - r);
    *ok = 0;
    return 0;
}

static void wall_update(void)
{
    // 새 측정값이 들어왔을 때만 계산 (센서당 약 180 ms)
    uint32_t sl = Sonar_Seq(SONAR_L), sr = Sonar_Seq(SONAR_R);
    if (sl == m.seq_l && sr == m.seq_r) return;
    m.seq_l = sl; m.seq_r = sr;
    uint8_t ok; float e = lateral_error(&ok);
    uint32_t now = Board_Ms();
    if (!ok || m.v < 40.0f) { m.corr_v *= 0.5f; m.e_prev_ms = 0; return; }
    float de = 0;
    if (m.e_prev_ms && now - m.e_prev_ms < 400) de = (e - m.e_prev) * 1000.0f / (float)(now - m.e_prev_ms);
    m.e_prev = e; m.e_prev_ms = now;
    // 오른쪽으로 벗어남(e>0) → 왼쪽으로 틀기 = 오른바퀴 빠르게
    m.corr_v = clampf(K_WALL * e + KD_WALL * de, -WALL_CORR_MAX, WALL_CORR_MAX);
}

static void ctrl_step(void);

// 1 ms 틱마다 불림. CTRL_DT_MS(2 ms)마다 한 번 제어 계산
static void ctrl_1ms(void)
{
    if (!m.active) return;
    if (++tick_div < CTRL_DT_MS) return;
    tick_div = 0;
    uint32_t c0 = Board_Cycles();
    ctrl_step();
    Stat_Add(&ctrl_st, Board_Cycles() - c0);   // 제어 계산 실행 시간 (측정 모드)
}

static void ctrl_step(void)
{
    // 1) 사다리꼴 프로파일: 남은 거리에서 멈출 수 있는 속도 이하로
    float remain = m.dist - m.s;
    float vstop  = sqrtf(2.0f * ACC_MM_S2 * (remain > 0 ? remain : 0));
    float vt     = m.vmax < vstop ? m.vmax : vstop;
    if (m.v < vt) { m.v += ACC_MM_S2 * DT; if (m.v > vt) m.v = vt; }
    else          { m.v = vt; }
    m.s += m.v * DT;
    if (m.s >= m.dist) { m.s = m.dist; m.v = 0; }

    // 2) 벽 보고 좌우 보정 (전진할 때만)
    if (m.follow) wall_update(); else m.corr_v = 0;
    m.corr_s += m.corr_v * DT;

    // 3) 바퀴별 목표 → duty
    float pl = (Encoder_L() - m.l0) / ENC_COUNTS_PER_MM;
    float pr = (Encoder_R() - m.r0) / ENC_COUNTS_PER_MM;
    float vl = (pl - m.pl_prev) / DT, vr = (pr - m.pr_prev) / DT;
    m.pl_prev = pl; m.pr_prev = pr;
    float refl = m.sl * m.s - m.corr_s, refr = m.sr * m.s + m.corr_s;
    float vrl  = m.sl * m.v - m.corr_v, vrr  = m.sr * m.v + m.corr_v;
    float el = refl - pl, er = refr - pr;
    m.done_mm = (m.sl * pl + m.sr * pr) * 0.5f;

    if (fabsf(el) > ERR_ABORT_MM || fabsf(er) > ERR_ABORT_MM) {   // 바퀴가 못 따라옴
        Motor_Off(); m.active = 0; m.error = 1; return;
    }
    // 4) 끝: 목표에 닿고 오차 작으면 (또는 0.3초 지나면) 정지
    if (m.s >= m.dist) {
        m.settle += CTRL_DT_MS;
        if ((fabsf(el) < 1.5f && fabsf(er) < 1.5f) || m.settle > 300) {
            Motor_Off(); m.active = 0; return;
        }
    }
    int dl = wheel_duty(refl, vrl, pl, vl), dr = wheel_duty(refr, vrr, pr, vr);
    Motor_Set(dl, dr);
    if (probe) {                                 // 측정 모드: 이번 제어 주기 값 기록
        MotionSample s = { { refl, refr }, { vrl, vrr }, { pl, pr }, { vl, vr }, { dl, dr } };
        probe(&s);
    }
}

static void start(float dist, float vmax, int8_t sl, int8_t sr, uint8_t follow)
{
    m.active = 0;
    m.dist = dist; m.vmax = vmax; m.s = 0; m.v = 0;
    m.sl = sl; m.sr = sr; m.follow = follow;
    m.corr_v = 0; m.corr_s = 0; m.settle = 0; m.error = 0; m.done_mm = 0;
    m.l0 = Encoder_L(); m.r0 = Encoder_R();
    m.pl_prev = 0; m.pr_prev = 0; m.e_prev_ms = 0;
    m.seq_l = Sonar_Seq(SONAR_L); m.seq_r = Sonar_Seq(SONAR_R);
    tick_div = 0;
    m.active = 1;                    // 마지막에 켬 (인터럽트가 반쯤 바뀐 값을 안 보게)
}

void Motion_Init(void) { Board_SetCtrlHook(ctrl_1ms); }

void Motion_Forward(float mm, float vmax, uint8_t wall_follow)
{
    if (mm >= 0) start(mm, vmax, +1, +1, wall_follow);
    else         start(-mm, vmax, -1, -1, 0);
}

void Motion_Turn(float deg, float vmax)
{
    float arc = TRACK_MM * 3.14159265f * fabsf(deg) / 360.0f;   // 바퀴 하나가 도는 호 길이
    if (deg > 0) start(arc, vmax, -1, +1, 0);    // 왼쪽(반시계): 왼바퀴 뒤로, 오른바퀴 앞으로
    else         start(arc, vmax, +1, -1, 0);
}

uint8_t Motion_Busy(void)  { return m.active; }
uint8_t Motion_Error(void) { return m.error; }
void    Motion_Abort(void) { m.active = 0; Motor_Off(); }
void    Motion_SetSideCenter(int mm) { side_center = mm; }
int     Motion_SideCenter(void) { return side_center; }
float   Motion_Done_mm(void) { return m.done_mm; }

/* ---------- 측정 모드용 ---------- */
void Motion_SetProbe(void (*fn)(const MotionSample *s)) { probe = fn; }
void Motion_SetGains(float kff, float kp, float kd, int duty_min) { g_kff = kff; g_kp = kp; g_kd = kd; g_dmin = duty_min; }
void Motion_ResetGains(void) { Motion_SetGains(KFF_V, KP_POS, KD_POS, DUTY_MIN); }
void Motion_CtrlStats(LoopStats *out) { __disable_irq(); *out = ctrl_st; __enable_irq(); }
void Motion_CtrlStatsReset(void) { __disable_irq(); memset(&ctrl_st, 0, sizeof ctrl_st); __enable_irq(); }
