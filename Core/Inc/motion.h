/*
 * motion.h — 2층 동작 제어 (드라이버 위, 미로는 모름)
 *
 *   Motion_Forward(250, V_EXPLORE, 1)  // 한 칸 전진, 옆벽 보고 가운데 맞추기
 *   Motion_Turn(-90, V_TURN)           // 제자리 오른쪽 90° (+ = 왼쪽/반시계)
 *   while (Motion_Busy()) {}           // 끝날 때까지 (제어는 1 ms 인터럽트 안에서 돎)
 *
 * 방식: 두 바퀴가 각자 "지금쯤 여기 있어야 한다"는 목표 위치(사다리꼴 속도 프로파일)를
 *       따라가게 PWM을 줌 (앞먹임 + PD). 전진할 때는 옆 초음파로 좌우 속도차를 더해
 *       통로 가운데로 붙음.
 */
#ifndef MOTION_H_
#define MOTION_H_
#include <stdint.h>

void    Motion_Init(void);                               // 1 ms 제어 훅 등록
void    Motion_Forward(float mm, float vmax, uint8_t wall_follow);   // mm < 0 이면 후진
void    Motion_Turn(float deg, float vmax);              // + 왼쪽(반시계), - 오른쪽
uint8_t Motion_Busy(void);
uint8_t Motion_Error(void);                              // 1 = 오차가 커서 멈춤 (걸림·모터 방향)
void    Motion_Abort(void);                              // 즉시 정지
void    Motion_SetSideCenter(int mm);                    // 칸 가운데일 때 옆 센서 거리 (출발 칸에서 보정)
int     Motion_SideCenter(void);
float   Motion_Done_mm(void);                            // 이번 동작에서 바퀴가 간 거리 (평균, mm)

#endif /* MOTION_H_ */
