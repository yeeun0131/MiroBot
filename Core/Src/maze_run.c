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
 * 최단주행: 벽을 안 읽고, 이어진 직진 칸을 한 번에 빠르게 달림
 */
#include "maze_run.h"
#include "drv.h"
#include "motion.h"
#include "maze_app.h"
#include "robot_cfg.h"
#include "measure.h"
#include <stdio.h>

static const char *menu[] = {
    "RUN MAZE", "SENSOR VIEW", "CAL PUSH 25cm", "CAL TURN 4x90",
    "CAL 1 CELL", "MAZE BY HAND", "MOTOR TEST", "MEASURE",
};
#define N_MENU (int)(sizeof menu / sizeof menu[0])
static int sel;

static const char *act_name[] = { "FWD", "RIGHT", "BACK", "LEFT", "STOP", "STUCK" };
static const char dirc[4] = { 'N', 'E', 'S', 'W' };

enum { OK = 0, USER_STOP = -1, MOTION_ERR = -2 };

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

// 몸통 가운데 기준 회전의 앞 두 단계: 몸통 가운데까지 앞으로 → 제자리 회전
// (세 번째 단계 "뒤로 PIVOT_FWD_MM" 은 부르는 쪽에서 처리: 미로에서는 다음 전진에 합침)
static int turn_body_start(float deg)
{
    int r;
    Motion_Forward(PIVOT_FWD_MM, V_ALIGN, 0);
    if ((r = wait_motion()) != OK) return r;
    Motion_Turn(deg, V_TURN);
    if ((r = wait_motion()) != OK) return r;
    return pause_ms(80);
}

// 몸통 가운데를 중심으로 deg 만큼 회전 (+ 왼쪽). 끝나면 몸통 가운데는 처음 자리
static int turn_body(float deg)
{
    int r = turn_body_start(deg);
    if (r != OK) return r;
    Motion_Forward(-PIVOT_FWD_MM, V_ALIGN, 0);
    return wait_motion();
}

// 동작 실행: (몸통 가운데 기준) 회전 → cells 칸 전진
static int do_move(MazeRel a, int cells, float v)
{
    int r;
    float dist = cells * CELL_MM;
    if (a != REL_FRONT) {
        float deg = (a == REL_RIGHT) ? -90.0f : (a == REL_LEFT) ? 90.0f : 180.0f;
        if ((r = turn_body_start(deg)) != OK) return r;
        dist -= PIVOT_FWD_MM;            // "뒤로 PIVOT_FWD_MM → 앞으로 cells 칸" 을 한 번에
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

// 정지/에러 화면 → 버튼 누르면 메뉴로
static void stop_screen(int why)
{
    Motor_Off();
    if (why == USER_STOP) { Lcd_Line(1, "STOPPED (btn)"); printf("Stopped by button\r\n"); }
    else if (why == MOTION_ERR) {
        Lcd_Line(1, "MOTION ERR");
        printf("Motion error: wheel could not follow (hit wall? motor dir? battery?) -> MOTOR TEST menu\r\n");
    }
    print_map();
    Button_Clear();
    while (Button_Get() == BTN_NONE) {}
}

/* ================= 미로 주행 ================= */
static int fast_run(void)
{
    MazeApp_StartFast();
    printf("FAST RUN\r\n");
    MazeRel pending = MazeApp_Step(0, 0, 0);       // 최단주행은 벽을 안 읽음
    while (pending <= REL_LEFT) {
        MazeRel a = pending;
        int n = 1;
        for (;;) {                                  // 이어지는 직진은 한 번에
            MazeRel b = MazeApp_Step(0, 0, 0);
            if (b == REL_FRONT) n++; else { pending = b; break; }
        }
        printf("  %s + %d cell(s)\r\n", act_name[a], n);
        Lcd_Line(1, "%s +%d", act_name[a], n);
        int r = do_move(a, n, V_FAST);
        if (r != OK) return r;
        int mm[3];
        if ((r = pause_ms(SETTLE_MS)) != OK) return r;
        if ((r = read_sonar(mm, 1)) != OK) return r;
        if ((r = align_front(mm[SONAR_F])) != OK) return r;
    }
    return pending == REL_STOP ? OK : MOTION_ERR;
}

static void run_maze(void)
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
            Button_Clear();
            BtnEvent e;
            while ((e = Button_Get()) == BTN_NONE) {}
            if (e == BTN_LONG) return;
            Lcd_Line(1, "FAST in 2s");
            if ((r = pause_ms(2000)) != OK) { stop_screen(r); return; }
            r = fast_run();
            if (r != OK) { stop_screen(r); return; }
            Motor_Off();
            show_pose("");
            Lcd_Line(1, "GOAL! fast %d", mapp.moves[2]);
            printf("GOAL! fast run %d cells\r\n", mapp.moves[2]);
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
