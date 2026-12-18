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
int      Sonar_RawMm(uint8_t i);              // 중앙값 필터 전 마지막 값 (측정 모드용, -1 = 응답 없음)

/* ---------- 측정 모드용 (dev) ---------- */
// 실행 시간 통계. DWT 사이클 카운터 = CPU 클럭(100 MHz) → 1 사이클 10 ns. hist = 1 µs(100 사이클) 칸, 마지막 칸 = 그 이상
typedef struct { uint32_t n, max_cyc; uint64_t sum_cyc; uint32_t hist[64]; } LoopStats;
uint32_t Board_Cycles(void);                  // 지금 DWT->CYCCNT
void     Stat_Add(LoopStats *st, uint32_t cyc);
void     Board_IsrStats(LoopStats *out);      // 1 ms 틱 콜백 전체 실행 시간
void     Board_IsrStatsReset(void);
void     Motor_SetPwmKhz(int khz);            // 모터 PWM 주파수 (5, 10, 20, 25 kHz). 기본 5
int      Motor_PwmKhz(void);

/* 플래시 로그 (측정 모드 dev): 내부 플래시 섹터 5~7 (0x08020000~, 384 KB)에 printf 글자를 그대로 저장.
 * 전원 꺼져도 남음. 지우기는 FlashLog_Erase 로만 (섹터당 1~2초 CPU 멈춤 → 모터 꺼진 상태에서만) */
void     FlashLog_Start(void);       // 이제부터 printf 를 플래시에도 씀
void     FlashLog_Stop(void);        // 남은 글자 쓰고 끝. 가득 찼으면 1 반환하는 대신 FlashLog_Full 로 확인
uint8_t  FlashLog_Full(void);
uint32_t FlashLog_Used(void);        // 쓴 바이트
uint32_t FlashLog_Size(void);        // 전체 바이트
void     FlashLog_Dump(void);        // 저장된 글자 전부 UART 로
void     FlashLog_Erase(void);
void     FlashLog_Put(uint8_t c);     // __io_putchar 가 부름
void     FlashLog_Write(const char *s);   // UART 로는 안 보내고 플래시에만 (미로 주행 로그)

#endif /* DRV_H_ */
