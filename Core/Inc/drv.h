/*
 * drv.h — 1층 드라이버 (하드웨어만 다룸. 미로나 주행 규칙은 모름)
 *
 *   drv_board.c   : 타이머 시작, 1 ms 틱, 인터럽트 콜백, printf→UART2, 버튼, LCD 한 줄 출력
 *   drv_motor.c   : 왼/오른 바퀴 PWM (부호 있는 duty)
 *   drv_encoder.c : 왼/오른 엔코더 누적 카운트 (32비트)
 *   drv_sonar.c   : 초음파 3개 차례로 측정 (1 ms 틱 안에서 자동), mm 단위
 *
 * 위 층(motion.c)은 이 헤더의 함수만 씀. HAL 핸들(htimX)은 여기 아래로만 숨김.
 */
#ifndef DRV_H_
#define DRV_H_
#include <stdint.h>

/* ---------- 보드 ---------- */
void     Board_Init(void);                    // 타이머·PWM·엔코더 시작, LCD 찾기
uint32_t Board_Ms(void);                      // 부팅 후 ms
void     Board_SetCtrlHook(void (*fn)(void)); // 1 ms마다 인터럽트 안에서 불릴 함수 (motion)
void     Board_DelayMs(uint32_t ms);

/* ---------- 버튼 (B1, PC13) ---------- */
typedef enum { BTN_NONE = 0, BTN_SHORT, BTN_LONG } BtnEvent;
BtnEvent Button_Get(void);                    // 이벤트 하나 꺼내기 (없으면 BTN_NONE)
void     Button_Clear(void);

/* ---------- LCD 1602 ---------- */
uint8_t  Lcd_Ok(void);
void     Lcd_Clear(void);
void     Lcd_Line(uint8_t row, const char *fmt, ...);   // printf처럼, 16칸 채워서 출력

/* ---------- 모터 ---------- */
void     Motor_Set(int left, int right);      // -999 ~ +999, + = 앞으로
void     Motor_Off(void);

/* ---------- 엔코더 ---------- */
void     Encoder_Tick(void);                  // 1 ms 틱에서 호출 (16비트 → 32비트 누적)
int32_t  Encoder_L(void);                     // + = 앞으로
int32_t  Encoder_R(void);

/* ---------- 초음파 ---------- */
enum { SONAR_F = 0, SONAR_L = 1, SONAR_R = 2 };
void     Sonar_Tick(void);                    // 1 ms 틱에서 호출 (차례로 TRIG)
void     Sonar_EchoIsr(uint16_t pin);         // EXTI 콜백에서 호출
int      Sonar_Mm(uint8_t i);                 // 마지막 거리 mm, -1 = 응답 없음(멀다)
uint32_t Sonar_Seq(uint8_t i);                // 새 값이 들어올 때마다 +1

#endif /* DRV_H_ */
