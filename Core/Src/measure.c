/*
 * measure.c — 측정 모드 (dev 브랜치). 포트폴리오용 숫자·그래프 데이터를 만든다.
 *
 * 메뉴 (짧게 = 다음, 길게 = 실행. 실행 중 아무 버튼 = 멈춤)
 *   INFO          이론값 (칸당 틱, 90° 틱, 제어 주기, 초음파 갱신 간격 …)
 *   LOOP TIME     1 ms 인터럽트 / 제어 계산 실행 시간 (DWT 사이클 카운터, 10 ns 단위). 정지 5초 + 주행
 *   DEADBAND      정지마찰: duty 를 1씩 올려 바퀴가 처음 도는 duty, 내려서 멈추는 duty (바퀴 띄우고)
 *   DUTY SWEEP    duty → 정상상태 속도 곡선 (바퀴 띄우고). 기울기 = KFF 근거
 *   PWM 5k/20k    모터 PWM 주파수 바꾸기 (다시 켜면 5 kHz). SWEEP/DEADBAND 를 두 주파수로 비교
 *   STEP RESP     duty 계단 입력 → 속도 응답, 시정수 τ (바퀴 띄우고, 1 ms 기록)
 *   TRACK xx      한 칸(250 mm) 전진하며 목표/실제 위치·속도·duty 기록 (바닥). FF+PD / PD / FF / P 비교
 *   REPEAT CELL   한 칸 앞 → 한 칸 뒤 x10 (바닥). 반복 정밀도
 *   REPEAT TURN   오른쪽 90° x12 = 3바퀴 (바닥). 끝난 방향 오차 / 12 = 한 번 오차
 *   SONAR LOG     20초 동안 초음파 필터 전/후 값 (벽을 자로 잰 거리에 두고)
 *   TICKS/REV     바퀴를 손으로 10바퀴 → 한 바퀴 틱, 기어비, 실제 바퀴 지름
 *   LOG DUMP      내부 플래시에 저장된 측정 결과 전부 다시 보내기 (USB 연결하고 capture.py 켜고)
 *   LOG CLEAR     저장된 결과 지우기 (길게 = 지움, 3~6초)
 *
 * 플래시 저장: 측정마다 나가는 글자를 그대로 내부 플래시(384 KB)에도 이어서 씀 → 전원 꺼져도 남음.
 *   배터리로 측정 → 나중에 USB 꽂고 LOG DUMP. 가득 차면 "LOG FULL" (UART 로는 계속 나감)
 *
 * 출력: "#BEGIN 이름" / "#key=value" / CSV 머리줄 / 값들 / "#END"
 * printf 가 실수를 못 찍어서 (nano.specs) 실수는 x10 정수로 보냄 (열 이름 끝 _x10)
 */
#include "measure.h"
#include "drv.h"
#include "motion.h"
#include "robot_cfg.h"
#include <stdio.h>
#include <stdlib.h>

#define PI_F 3.14159265f

static const char *items[] = {
    "INFO", "LOOP TIME", "DEADBAND", "DUTY SWEEP", "PWM 5k/20k", "STEP RESP",
    "TRACK FF+PD", "TRACK PD", "TRACK FF", "TRACK P",
    "REPEAT CELL", "REPEAT TURN", "SONAR LOG", "TICKS/REV", "LOG DUMP", "LOG CLEAR", "EXIT",
};
#define N_ITEMS (int)(sizeof items / sizeof items[0])

/* 기록 버퍼 (48 KB, RAM 128 KB 중). 측정마다 다른 모양으로 씀 */
#define BUF_N 24000
static int16_t buf[BUF_N];
static volatile int buf_i, buf_max, buf_stride;
static volatile uint32_t buf_t0;

int16_t *Measure_Buffer(int *n) { *n = BUF_N; return buf; }

/* ---------------- 도우미 ---------------- */
static int16_t s16(float x) { return (int16_t)(x > 32767.f ? 32767 : (x < -32768.f ? -32768 : x)); }
static int16_t x10(float x) { return s16(x * 10.0f + (x >= 0 ? 0.5f : -0.5f)); }

static int wait_ms(uint32_t ms)                  // 기다리는 동안 버튼 → 멈춤(-1)
{
    uint32_t t0 = Board_Ms();
    while (Board_Ms() - t0 < ms)
        if (Button_Get() != BTN_NONE) { Motion_Abort(); Motor_Off(); return -1; }
    return 0;
}
static int wait_motion(void)
{
    while (Motion_Busy())
        if (Button_Get() != BTN_NONE) { Motion_Abort(); return -1; }
    return Motion_Error() ? -2 : 0;
}
static void wait_press(void) { Button_Clear(); while (Button_Get() == BTN_NONE) {} }
static int  hands_off(const char *what) { Lcd_Line(1, "%s 2s", what); return wait_ms(2000); }

static void begin(const char *name)
{
    printf("#BEGIN %s\r\n", name);
    printf("#pwm_khz=%d\r\n#enc_counts_per_mm_x100=%d\r\n#track_mm_x10=%d\r\n#ms=%lu\r\n",
           Motor_PwmKhz(), (int)(ENC_COUNTS_PER_MM * 100), (int)(TRACK_MM * 10), (unsigned long)Board_Ms());
}
static void end(void) { printf("#END\r\n"); }

static int32_t enc(int w) { return w ? Encoder_R() : Encoder_L(); }
static void    set1(int w, int d) { Motor_Set(w ? 0 : d, w ? d : 0); }

/* ---------------- INFO: 이론값 ---------------- */
static void m_info(void)
{
    float arc90 = TRACK_MM * PI_F / 4.0f;
    begin("info");
    printf("key,value\r\n");
    printf("cell_mm,%d\r\n", (int)CELL_MM);
    printf("enc_counts_per_mm_x100,%d\r\n", (int)(ENC_COUNTS_PER_MM * 100));
    printf("ticks_per_cell,%d\r\n", (int)(CELL_MM * ENC_COUNTS_PER_MM + 0.5f));
    printf("track_mm_x10,%d\r\n", (int)(TRACK_MM * 10));
    printf("arc90_mm_x10,%d\r\n", (int)(arc90 * 10));
    printf("ticks_per_90deg,%d\r\n", (int)(arc90 * ENC_COUNTS_PER_MM + 0.5f));
    printf("ctrl_period_ms,%d\r\n", CTRL_DT_MS);
    printf("tick_isr_period_ms,1\r\n");
    printf("pwm_khz,%d\r\n", Motor_PwmKhz());
    printf("sonar_gap_ms,%d\r\n", SONAR_GAP_MS);
    printf("sonar_update_per_sensor_ms,%d\r\n", SONAR_GAP_MS * 3);
    printf("move_between_sonar_updates_explore_mm_x10,%d\r\n", (int)(V_EXPLORE * SONAR_GAP_MS * 3 / 100));
    printf("move_between_sonar_updates_fast_mm_x10,%d\r\n", (int)(V_FAST * SONAR_GAP_MS * 3 / 100));
    printf("v_explore,%d\r\nv_fast,%d\r\nv_turn,%d\r\nacc,%d\r\n", (int)V_EXPLORE, (int)V_FAST, (int)V_TURN, (int)ACC_MM_S2);
    printf("kff_x100,%d\r\nkp_x100,%d\r\nkd_x100,%d\r\nduty_min,%d\r\nduty_max,%d\r\n",
           (int)(KFF_V * 100), (int)(KP_POS * 100), (int)(KD_POS * 100), DUTY_MIN, DUTY_MAX);
    printf("measure_buf_bytes,%d\r\n", (int)sizeof buf);
    printf("flash_log_used_bytes,%lu\r\nflash_log_size_bytes,%lu\r\n", (unsigned long)FlashLog_Used(), (unsigned long)FlashLog_Size());
    end();
    Lcd_Line(0, "cell %d tick", (int)(CELL_MM * ENC_COUNTS_PER_MM + 0.5f));
    Lcd_Line(1, "90deg %d tick", (int)(arc90 * ENC_COUNTS_PER_MM + 0.5f));
}

/* ---------------- LOOP TIME: DWT 로 실행 시간 ---------------- */
static void print_stats(const char *phase, const LoopStats *st)
{
    uint32_t avg = st->n ? (uint32_t)(st->sum_cyc / st->n) : 0;
    // 사이클 → ns (x10). 부하 = 1 ms(100000 사이클) 중 평균 → 0.01 % 단위 = avg/10
    printf("%s,%lu,%lu,%lu,%lu,%lu\r\n", phase, (unsigned long)st->n, (unsigned long)avg,
           (unsigned long)st->max_cyc, (unsigned long)(avg * 10u), (unsigned long)(st->max_cyc * 10u));
}

static void m_loop(void)
{
    LoopStats isr[2], ctl[2];
    Lcd_Line(1, "idle 5s");
    Board_IsrStatsReset(); Motion_CtrlStatsReset();
    if (wait_ms(5000)) return;
    Board_IsrStats(&isr[0]); Motion_CtrlStats(&ctl[0]);

    if (hands_off("LIFT/floor")) return;
    Lcd_Line(1, "moving +-250 x2");
    Board_IsrStatsReset(); Motion_CtrlStatsReset();
    for (int i = 0; i < 4; i++) {
        Motion_Forward((i & 1) ? -CELL_MM : CELL_MM, V_FAST, 0);
        if (wait_motion()) break;
        if (wait_ms(200)) return;
    }
    Board_IsrStats(&isr[1]); Motion_CtrlStats(&ctl[1]);

    begin("loop");
    printf("#cpu_hz=100000000\r\n#isr_period_us=1000\r\n#ctrl_period_us=%d\r\n", CTRL_DT_MS * 1000);
    printf("what,n,avg_cyc,max_cyc,avg_ns,max_ns\r\n");
    print_stats("isr_idle", &isr[0]);  print_stats("isr_moving", &isr[1]);
    print_stats("ctrl_idle", &ctl[0]); print_stats("ctrl_moving", &ctl[1]);
    end();
    begin("loop_hist");
    printf("bin_us,isr_idle,isr_moving,ctrl_moving\r\n");
    for (int b = 0; b < 64; b++)
        printf("%d,%lu,%lu,%lu\r\n", b, (unsigned long)isr[0].hist[b], (unsigned long)isr[1].hist[b], (unsigned long)ctl[1].hist[b]);
    end();
    uint32_t a = isr[1].n ? (uint32_t)(isr[1].sum_cyc / isr[1].n) : 0;
    Lcd_Line(0, "isr avg %lu.%02lu us", (unsigned long)(a / 100), (unsigned long)(a % 100));
    Lcd_Line(1, "max %lu.%02lu load%lu.%02lu%%", (unsigned long)(isr[1].max_cyc / 100), (unsigned long)(isr[1].max_cyc % 100),
             (unsigned long)(a / 1000), (unsigned long)((a / 10) % 100));
}

/* ---------------- DEADBAND: 정지마찰 duty ---------------- */
// 5 ms마다 duty 1씩. "움직임" = 최근 20 ms 동안 엔코더 3 카운트 이상
static int deadband_one(int w, int dir, int *start, int *stop)
{
    int32_t ring[4]; int k = 0, d;
    for (int i = 0; i < 4; i++) ring[i] = enc(w);
    *start = *stop = -1;
    for (d = 0; d <= DUTY_MAX; d++) {
        set1(w, dir * d);
        if (wait_ms(5)) return -1;
        int32_t e = enc(w), mv = labs(e - ring[k]); ring[k] = e; k = (k + 1) & 3;
        if (mv >= 3) { *start = d; break; }
    }
    if (*start < 0) { Motor_Off(); return 0; }
    if (wait_ms(300)) return -1;                    // 잠깐 돌게 둠
    for (int i = 0; i < 4; i++) ring[i] = enc(w);
    for (; d >= 0; d--) {
        set1(w, dir * d);
        if (wait_ms(5)) return -1;
        int32_t e = enc(w), mv = labs(e - ring[k]); ring[k] = e; k = (k + 1) & 3;
        if (mv <= 1) { *stop = d; break; }          // 20 ms 동안 거의 안 움직임 = 멈춤
    }
    Motor_Off();
    return wait_ms(500);
}

static void m_deadband(void)
{
    if (hands_off("LIFT wheels!")) return;
    begin("deadband");
    printf("#method=ramp 1 duty / 5 ms, moving = >=3 counts in 20 ms, stop = <=1 count in 20 ms\r\n");
    printf("wheel,dir,trial,start_duty,stop_duty\r\n");
    for (int w = 0; w < 2; w++)
        for (int dir = 1; dir >= -1; dir -= 2)
            for (int t = 1; t <= 5; t++) {
                int st, sp;
                Lcd_Line(1, "%s %s #%d", w ? "R" : "L", dir > 0 ? "fwd" : "back", t);
                if (deadband_one(w, dir, &st, &sp)) { end(); return; }
                printf("%s,%d,%d,%d,%d\r\n", w ? "R" : "L", dir, t, st, sp);
                Lcd_Line(1, "%s%c start %d", w ? "R" : "L", dir > 0 ? '+' : '-', st);
            }
    end();
}

/* ---------------- DUTY SWEEP: duty → 속도 ---------------- */
static void m_sweep(void)
{
    if (hands_off("LIFT wheels!")) return;
    begin("sweep");
    printf("#method=hold each duty 500 ms, speed from last 250 ms\r\n");
    printf("duty,vl_x10,vr_x10\r\n");
    for (int dir = 1; dir >= -1; dir -= 2) {
        for (int d = 0; d <= DUTY_MAX; d += 25) {
            Motor_Set(dir * d, dir * d);
            if (wait_ms(250)) { end(); return; }
            int32_t l0 = Encoder_L(), r0 = Encoder_R();
            if (wait_ms(250)) { end(); return; }
            float vl = (Encoder_L() - l0) / ENC_COUNTS_PER_MM / 0.25f;
            float vr = (Encoder_R() - r0) / ENC_COUNTS_PER_MM / 0.25f;
            printf("%d,%d,%d\r\n", dir * d, x10(vl), x10(vr));
            Lcd_Line(1, "d%4d L%4d R%4d", dir * d, (int)vl, (int)vr);
        }
        Motor_Off();
        if (wait_ms(800)) { end(); return; }
    }
    end();
}

static void m_pwm(void)
{
    int k = Motor_PwmKhz() == 5 ? 20 : 5;
    Motor_SetPwmKhz(k);
    printf("PWM now %d kHz (resets to 5 kHz on reboot)\r\n", k);
    Lcd_Line(1, "PWM now %d kHz", k);
}

/* ---------------- STEP RESP: 1 ms 기록 ---------------- */
// buf: [t, duty, encL, encR] x 1500. 0.1 s 정지 → 1 s duty → 0.4 s 정지
static volatile int     sr_duty;
static volatile int32_t sr_l0, sr_r0;
static void step_hook(void)
{
    int t = buf_i;
    if (t >= buf_max) return;
    int d = (t >= 100 && t < 1100) ? sr_duty : 0;
    Motor_Set(d, d);
    int16_t *p = &buf[t * 4];
    p[0] = (int16_t)t; p[1] = (int16_t)d;
    p[2] = (int16_t)(Encoder_L() - sr_l0); p[3] = (int16_t)(Encoder_R() - sr_r0);
    buf_i = t + 1;
    if (buf_i >= buf_max) Motor_Off();
}

static void m_step(void)
{
    static const int levels[] = { 400, 600, 800 };
    if (hands_off("LIFT wheels!")) return;
    for (int i = 0; i < 3; i++) {
        Lcd_Line(1, "step duty %d", levels[i]);
        buf_i = 0; buf_max = 1500; sr_duty = levels[i];
        sr_l0 = Encoder_L(); sr_r0 = Encoder_R();
        Board_SetCtrlHook(step_hook);
        while (buf_i < buf_max)
            if (Button_Get() != BTN_NONE) { buf_max = 0; break; }
        Board_SetCtrlHook(0); Motor_Off(); Motion_Init();
        if (buf_max == 0) return;
        printf("#BEGIN step\r\n#pwm_khz=%d\r\n#enc_counts_per_mm_x100=%d\r\n#duty=%d\r\n#dt_ms=1\r\n",
               Motor_PwmKhz(), (int)(ENC_COUNTS_PER_MM * 100), levels[i]);
        printf("t_ms,duty,enc_l,enc_r\r\n");
        for (int t = 0; t < 1500; t++)
            printf("%d,%d,%d,%d\r\n", buf[t * 4], buf[t * 4 + 1], buf[t * 4 + 2], buf[t * 4 + 3]);
        end();
        if (wait_ms(800)) return;
    }
}

/* ---------------- TRACK: 제어 추종 기록 ---------------- */
// buf: 한 줄 11칸 (t, refL, vrefL, posL, velL, dutyL, refR, vrefR, posR, velR, dutyR)
#define TR_W 11
static void track_probe(const MotionSample *s)
{
    int i = buf_i;
    if ((i + 1) * TR_W > BUF_N) return;
    int16_t *p = &buf[i * TR_W];
    p[0] = (int16_t)(Board_Ms() - buf_t0);
    for (int w = 0; w < 2; w++) {
        int16_t *q = p + 1 + w * 5;
        q[0] = x10(s->ref[w]); q[1] = x10(s->vref[w]); q[2] = x10(s->pos[w]); q[3] = x10(s->vel[w]); q[4] = (int16_t)s->duty[w];
    }
    buf_i = i + 1;
}

static void m_track(const char *name, float kff, float kp, float kd)
{
    if (hands_off("floor, 1 cell")) return;
    Lcd_Line(1, "%s", name);
    Motion_SetGains(kff, kp, kd, DUTY_MIN);
    buf_i = 0; buf_t0 = Board_Ms();
    Motion_SetProbe(track_probe);
    Motion_Forward(CELL_MM, V_FAST, 0);                 // 옆벽 보정 끔 (제어만 보기)
    int r = wait_motion();
    if (r != -1) wait_ms(300);
    Motion_SetProbe(0);
    Motion_ResetGains();
    int n = buf_i;
    begin(name);
    printf("#kff_x100=%d\r\n#kp_x100=%d\r\n#kd_x100=%d\r\n#duty_min=%d\r\n#dist_mm=%d\r\n#vmax=%d\r\n#acc=%d\r\n#ctrl_period_ms=%d\r\n#result=%s\r\n#enc_mm_x10=%d\r\n",
           (int)(kff * 100), (int)(kp * 100), (int)(kd * 100), DUTY_MIN, (int)CELL_MM, (int)V_FAST, (int)ACC_MM_S2,
           CTRL_DT_MS, r == 0 ? "ok" : (r == -2 ? "motion_error" : "stopped"), x10(Motion_Done_mm()));
    printf("t_ms,ref_l_x10,vref_l_x10,pos_l_x10,vel_l_x10,duty_l,ref_r_x10,vref_r_x10,pos_r_x10,vel_r_x10,duty_r\r\n");
    for (int i = 0; i < n; i++) {
        int16_t *p = &buf[i * TR_W];
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n", p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10]);
    }
    end();
    Lcd_Line(1, "%s %s", r == 0 ? "ok" : "ERR", name);
}

/* ---------------- REPEAT ---------------- */
static void m_repeat_cell(void)
{
    if (hands_off("floor +-1cell")) return;
    begin("repeat_cell");
    printf("#note=forward 1 cell then back 1 cell, x10. Mark the start, measure final offset with a ruler\r\n");
    printf("trial,dir,ticks_l,ticks_r,enc_mm_x10,result\r\n");
    for (int t = 1; t <= 10; t++)
        for (int dir = 1; dir >= -1; dir -= 2) {
            Lcd_Line(1, "#%d %s", t, dir > 0 ? "fwd" : "back");
            int32_t l0 = Encoder_L(), r0 = Encoder_R();
            Motion_Forward(dir * CELL_MM, V_EXPLORE, 0);
            int r = wait_motion();
            if (r == -1) { end(); return; }
            if (wait_ms(400)) { end(); return; }
            printf("%d,%d,%ld,%ld,%d,%s\r\n", t, dir, (long)(Encoder_L() - l0), (long)(Encoder_R() - r0),
                   x10(Motion_Done_mm()), r == 0 ? "ok" : "motion_error");
            if (r) { end(); return; }
        }
    end();
}

static void m_repeat_turn(void)
{
    if (hands_off("floor 12x90")) return;
    begin("repeat_turn");
    printf("#note=right 90 deg x12 = 3 turns. Measure final heading error (deg) by hand\r\n");
    printf("trial,ticks_l,ticks_r,result\r\n");
    for (int t = 1; t <= 12; t++) {
        Lcd_Line(1, "right 90 #%d", t);
        int32_t l0 = Encoder_L(), r0 = Encoder_R();
        Motion_Turn(-90, V_TURN);
        int r = wait_motion();
        if (r == -1) { end(); return; }
        if (wait_ms(400)) { end(); return; }
        printf("%d,%ld,%ld,%s\r\n", t, (long)(Encoder_L() - l0), (long)(Encoder_R() - r0), r == 0 ? "ok" : "motion_error");
        if (r) { end(); return; }
    }
    end();
    Lcd_Line(1, "heading err? deg");
}

/* ---------------- SONAR LOG ---------------- */
static void m_sonar(void)
{
    uint32_t seq[3], t0 = Board_Ms();
    int n = 0;
    for (int i = 0; i < 3; i++) seq[i] = Sonar_Seq(i);
    Button_Clear();
    while (Board_Ms() - t0 < 20000 && (n + 1) * 4 <= BUF_N) {
        if (Button_Get() != BTN_NONE) break;
        for (int i = 0; i < 3; i++) {
            if (Sonar_Seq(i) == seq[i]) continue;
            seq[i] = Sonar_Seq(i);
            int16_t *p = &buf[n * 4];
            p[0] = (int16_t)(Board_Ms() - t0); p[1] = (int16_t)i; p[2] = (int16_t)Sonar_RawMm(i); p[3] = (int16_t)Sonar_Mm(i);
            n++;
        }
        if ((Board_Ms() - t0) % 500 == 0)
            Lcd_Line(1, "F%4d L%4d R%4d", Sonar_Mm(SONAR_F), Sonar_Mm(SONAR_L), Sonar_Mm(SONAR_R));
    }
    begin("sonar");
    printf("#note=raw = before median filter, filt = median of last 3. -1 = no echo. Write the true distance in the file name\r\n");
    printf("t_ms,sensor,raw_mm,filt_mm\r\n");
    for (int i = 0; i < n; i++)
        printf("%d,%c,%d,%d\r\n", buf[i * 4], "FLR"[buf[i * 4 + 1]], buf[i * 4 + 2], buf[i * 4 + 3]);
    end();
}

/* ---------------- TICKS/REV ---------------- */
static void m_ticks_rev(void)
{
    int32_t l0 = Encoder_L(), r0 = Encoder_R();
    Lcd_Line(0, "turn wheel 10rev");
    Button_Clear();
    while (Button_Get() == BTN_NONE) {
        Lcd_Line(1, "L%6ld R%6ld", (long)(Encoder_L() - l0), (long)(Encoder_R() - r0));
        Board_DelayMs(150);
    }
    int32_t dl = labs(Encoder_L() - l0), dr = labs(Encoder_R() - r0);
    int32_t c = dl > dr ? dl : dr;                       // 손으로 돌린 바퀴
    begin("ticks_rev");
    printf("#note=one wheel turned 10 revolutions by hand. encoder 7 PPR x4 = 28 counts per motor rev\r\n");
    printf("key,value\r\n");
    printf("counts_l,%ld\r\ncounts_r,%ld\r\n", (long)dl, (long)dr);
    printf("counts_per_rev_x10,%ld\r\n", (long)c);
    printf("gear_ratio_x100,%ld\r\n", (long)(c * 100 / 10 / 28));
    // 실제 바퀴 지름 = 한 바퀴 카운트 / (cnt/mm) / π
    printf("effective_wheel_diameter_mm_x10,%d\r\n", (int)(c / 10.0f / ENC_COUNTS_PER_MM / PI_F * 10.0f + 0.5f));
    end();
    Lcd_Line(1, "rev %ld gear %ld", (long)(c / 10), (long)(c / 10 / 28));
}

/* ---------------- 플래시 로그 ---------------- */
static void m_log_dump(void)
{
    Lcd_Clear();
    Lcd_Line(0, "LOG DUMP");
    Lcd_Line(1, "%luKB sending", (unsigned long)(FlashLog_Used() / 1024));
    printf("\r\n== LOG DUMP ==\r\n");
    FlashLog_Dump();
    Lcd_Line(1, "done. press B1");
    wait_press();
}
static void m_log_clear(void)
{
    Lcd_Clear();
    Lcd_Line(0, "CLEAR %luKB?", (unsigned long)(FlashLog_Used() / 1024));
    Lcd_Line(1, "long=yes short=no");
    Button_Clear();
    BtnEvent e;
    while ((e = Button_Get()) == BTN_NONE) {}
    if (e != BTN_LONG) return;
    Motion_Abort(); Motor_Off();
    Lcd_Line(1, "ERASING...");
    FlashLog_Erase();
    printf("#LOG CLEARED\r\n");
    Lcd_Line(1, "cleared. B1");
    wait_press();
}

/* ---------------- 메뉴 ---------------- */
void Measure_Menu(void)
{
    int s = 0;
    for (;;) {
        Lcd_Clear();
        Lcd_Line(0, ">%s", items[s]);
        Lcd_Line(1, "M%d short=next", s);
        Button_Clear();
        BtnEvent e;
        while ((e = Button_Get()) == BTN_NONE) {}
        if (e == BTN_SHORT) { s = (s + 1) % N_ITEMS; continue; }
        if (s == N_ITEMS - 1) return;                   // EXIT

        if (s == 14) { m_log_dump(); continue; }
        if (s == 15) { m_log_clear(); continue; }

        Lcd_Clear();
        Lcd_Line(0, "%s", items[s]);
        FlashLog_Start();                               // 이번 측정 글자를 플래시에도 저장
        printf("\r\n== MEASURE %s ==\r\n", items[s]);
        Button_Clear();
        switch (s) {
        case 0:  m_info();        break;
        case 1:  m_loop();        break;
        case 2:  m_deadband();    break;
        case 3:  m_sweep();       break;
        case 4:  m_pwm();         break;
        case 5:  m_step();        break;
        case 6:  m_track("track_ffpd", KFF_V, KP_POS, KD_POS); break;
        case 7:  m_track("track_pd",   0.0f,  KP_POS, KD_POS); break;
        case 8:  m_track("track_ff",   KFF_V, 0.0f,   0.0f);   break;
        case 9:  m_track("track_p",    0.0f,  KP_POS, 0.0f);   break;
        case 10: m_repeat_cell(); break;
        case 11: m_repeat_turn(); break;
        case 12: m_sonar();       break;
        case 13: m_ticks_rev();   break;
        }
        Motion_Abort(); Motor_Off(); Motion_SetProbe(0); Motion_ResetGains(); Motion_Init();
        FlashLog_Stop();
        if (FlashLog_Full()) Lcd_Line(0, "LOG FULL");
        printf("(done) press B1\r\n");
        wait_press();
    }
}
