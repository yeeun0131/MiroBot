/*
 * robot_cfg.h — MZ-S 로봇 치수와 보정값 (여기만 고치면 됨)
 *
 * ★ 처음 한 번 보정 순서 (메뉴는 maze_run.c 참고)
 *   1) "CAL PUSH 25cm" : 로봇을 손으로 자 옆을 따라 정확히 250 mm 밀기
 *      → LCD에 나온 cnt/mm 값을 ENC_COUNTS_PER_MM 에 넣기
 *   2) "CAL TURN 4x90" : 제자리에서 오른쪽 90°를 4번 → 처음 방향으로 돌아와야 함
 *      덜 돌면 TRACK_MM 을 키우고, 더 돌면 줄이기 (4바퀴 뒤 1° 오차 ≈ 0.37 mm = TRACK_MM / 360)
 *   3) "CAL 1 CELL"    : 한 칸 전진. 250 mm 보다 짧으면/길면 1)을 다시 확인
 *   4) "SENSOR VIEW"   : 로봇 몸통 가운데(뒤에서 BODY_LEN_MM/2)를 칸 가운데에 두고 앞벽을 보게 하면
 *      F 값 → FRONT_STOP_MM, 양옆 벽 있는 칸 가운데에서 L/R 값 → SIDE_CENTER_MM
 *   5) 모터가 반대로 돌거나 좌우가 바뀌면 MOTOR_* 값 4개만 바꾸기
 */
#ifndef ROBOT_CFG_H_
#define ROBOT_CFG_H_

/* ---------- 미로 ---------- */
#define CELL_MM           250.0f   // 벽 중심 간격 (칸 크기)
#define GOAL_X            3        // 도착 칸 (출발 (0,0), 북쪽을 보고 시작). 시연 미로 ①~⑤는 (2,2)용으로 설계됨
#define GOAL_Y            3
#define WALL_MM           150      // 칸 가운데에서 이보다 가까우면 벽

/* ---------- 바퀴 / 엔코더 ---------- */
// 엔코더 카운트 / 바퀴가 굴러간 mm.  ★ "CAL PUSH 25cm" 로 잰 값으로 바꾸기
// 기본값 = 7 펄스 x 4(4체배) x 기어 100:1 / (π x 45 mm) = 19.8  (기어비 모름 → 꼭 보정)
#define ENC_COUNTS_PER_MM 19.03f   // 12/18 바퀴 위치 바꾼 뒤 CAL PUSH 3회 평균 (L/R 6회 평균 4757 cnt / 250 mm). 이전 18.80
// 바퀴 간격 (왼/오른 바퀴 중심 사이, 회전 각도 계산에 씀)
//   계산값 = 145 전체폭 - 17 바퀴폭 = 128 mm
//   → CAL TURN 4x90 으로 덜 돌면 키우고 더 돌면 줄여서 134 mm 로 보정
//   (실제 회전 중심이 더 바깥: 타이어 접지면이 넓고 회전 중 조금 미끄러짐)
#define TRACK_MM          134.0f

/* ---------- 몸통 / 회전 중심 ---------- */
// 바퀴 두 개로 도는 로봇은 바퀴축 가운데를 중심으로만 제자리 회전할 수 있음.
// 몸통 가운데를 중심으로 돌려면: 몸통 가운데까지 앞으로 PIVOT_FWD_MM → 제자리 회전 → 뒤로 PIVOT_FWD_MM
// (그러면 몸통 가운데는 제자리, 방향만 바뀜. 미로에서는 뒤로 가는 몫을 다음 전진에서 빼서 한 번에 감)
#define BODY_LEN_MM       135.0f   // 1층 몸통 세로 길이 (12/18 실측)
#define AXLE_FROM_REAR_MM 31.5f    // 몸통 뒤 끝 → 바퀴 중심 (12/18 실측)
#define PIVOT_FWD_MM      (BODY_LEN_MM / 2.0f - AXLE_FROM_REAR_MM)   // 몸통 가운데가 바퀴축보다 앞 = 36 mm
#define TURN_FRONT_CLEAR_MM 30.0f // 앞벽 있을 때: 회전 전에 앞 센서 값이 이만큼 남을 때까지만 앞으로 감
                                   // (바퀴가 뒤쪽이라 돌 때 앞 모서리가 앞면보다 약 22 mm 더 멀리 쓸고 감 + 여유. 긁으면 키우기)

/* ---------- 모터 / 엔코더 배선 ---------- */
// 로봇 앞 = 초음파 쪽. 12/17 시험: 배선이 반대쪽을 앞으로 보고 되어 있어서
// 모터는 A채널이 오른바퀴, B채널이 왼바퀴 (앞뒤도 반대). 엔코더는 TIM1이 왼바퀴, TIM4가 오른바퀴.
// 확인법: SENSOR VIEW 에서 왼바퀴만 손으로 앞으로 돌리면 eL 만 + 로 커져야 함 (엔코더)
//         MOTOR TEST 에서 LEFT fwd 때 왼바퀴가 앞으로 돌아야 함 (모터) → 마지막 줄 OK
// MOTOR TEST 결과가 "swap MOTOR_L/R_CH" → 엔코더 또는 모터의 좌우가 서로 다름
//                    "MOTOR_L_SIGN -1"   → 모터 방향과 엔코더 방향이 서로 다름
#define MOTOR_L_CH        1        // 0 = A채널 (ENA, IN1/IN2), 1 = B채널 (ENB, IN3/IN4)
#define MOTOR_R_CH        0
#define MOTOR_L_SIGN      (-1)
#define MOTOR_R_SIGN      (-1)     // 12/17: +1 로 바꿔보니 오른바퀴가 뒤로 돎 → -1 이 맞음
#define ENC_SWAP_LR       0        // 0 = 왼바퀴 엔코더 TIM1(PA8/PA9), 오른바퀴 TIM4(PB6/PB7). 12/17 CAL 1 CELL로 확인
#define ENC_L_SIGN        (+1)     // 로봇이 앞으로 갈 때 + 가 되게 (CAL PUSH 로 확인)
#define ENC_R_SIGN        (-1)

/* ---------- 속도 (mm/s, mm/s^2) ---------- */
#define V_EXPLORE         100.0f   // 탐색/복귀 전진
#define V_FAST            180.0f   // 최단주행 직선
#define ACC_MM_S2         300.0f   // 가속도 (바퀴 미끄러지면 줄이기)
#define V_TURN            70.0f    // 회전할 때 바퀴 속도
#define V_ALIGN           60.0f    // 앞벽 거리 맞출 때

/* ---------- 바퀴 위치 제어 (PWM 0~999) ---------- */
#define CTRL_DT_MS        2        // 제어 주기
#define KP_POS            30.0f    // 위치 오차 1 mm 당 duty
#define KD_POS            0.8f     // 속도 오차 1 mm/s 당 duty
#define KFF_V             2.2f     // 목표속도 1 mm/s 당 duty (앞먹임)
#define DUTY_MIN          300      // 이보다 작으면 모터가 안 돌아서 바닥값 더함 (12/17: duty 400은 못 돌림)
#define DUTY_MAX          950
#define ERR_ABORT_MM      40.0f    // 위치 오차가 이만큼 벌어지면 멈춤 (모터 방향/배선 오류, 걸림)

/* ---------- 벽 보고 가운데 맞추기 ---------- */
#define SIDE_CENTER_MM    72       // 칸 가운데일 때 옆 센서 → 벽 거리 (출발 칸에서 자동 보정됨)  // 12/17 실측 L75 R68 평균
#define SIDE_USE_MM       130      // 이보다 멀면 옆벽 없다고 보고 안 씀
#define K_WALL            0.3f     // 가운데에서 1 mm 벗어날 때 좌우 속도차 (mm/s). 크면 지그재그
#define KD_WALL           0.4f     // 벗어나는 속도 1 mm/s 당 좌우 속도차 (흔들림 줄이기)
#define WALL_CORR_MAX     30.0f    // 좌우 속도차 최대 (mm/s)
#define FRONT_STOP_MM     51       // ★ 다시 재기: 몸통 가운데가 칸 가운데일 때 앞 센서 → 앞벽 거리 (51 = 12/17, 바퀴 옮기기 전, 바퀴축 기준)
#define FRONT_ALIGN_MAX   60       // 앞벽 맞춤으로 움직일 최대 거리 (mm)

/* ---------- 초음파 ---------- */
#define SONAR_GAP_MS      60       // 센서 하나 쏘고 다음 센서까지 (서로 간섭 방지). 40은 미로 안에서 R이 튐
#define SETTLE_MS         150      // 멈춘 뒤 벽 읽기 전 기다림

#endif /* ROBOT_CFG_H_ */
