/* hw_test_old.c — 처음 부품 테스트 (백업 hw_test.c.txt 그대로). Core\Inc\hw_test.h 의 HW_TEST_OLD 가 1 일 때만 빌드됨 */
#include "hw_test.h"
#if HW_TEST_OLD
/*
 * hw_test.c — MZ-S 배선 확인용 부품 테스트 (CubeMX project.ioc 핀맵 기준)
 *
 * 파란 버튼(B1, PC13)을 누를 때마다 다음 테스트로 넘어감:
 *   0. 초음파 3개 : LCD에 앞/왼/오른 거리(cm). 손을 대 보며 확인
 *   1. 엔코더     : 바퀴를 손으로 돌리면 왼/오른 카운트가 바뀜 (모터 꺼짐)
 *   2. 모터       : 바퀴를 바닥에서 띄우고! A채널(ENA,IN1/2) → B채널(ENB,IN3/4)을
 *                   정방향·역방향 1.5초씩 돌리고, 어느 엔코더가 어느 방향으로 움직였는지 알려 줌
 * 항상 : LD2가 0.5초마다 깜빡이면 정상. 0.1초로 빠르게 깜빡이면 I2C에서 LCD를 못 찾은 것.
 * UART2(ST-LINK 가상 COM, 115200 8N1)로도 같은 내용이 나옴.
 */
#include "main.h"
#include "hw_test.h"
#include "lcd.h"
#include <stdio.h>
#include <string.h>

extern I2C_HandleTypeDef  hi2c1;
extern TIM_HandleTypeDef  htim1;   // 왼 엔코더 (PA8/PA9)
extern TIM_HandleTypeDef  htim2;   // 1 ms 인터럽트
extern TIM_HandleTypeDef  htim3;   // 모터 PWM CH3=ENA(PB0), CH4=ENB(PB1), 0~999
extern TIM_HandleTypeDef  htim4;   // 오른 엔코더 (PB6/PB7)
extern TIM_HandleTypeDef  htim5;   // 1 us 카운터 (32비트)
extern UART_HandleTypeDef huart2;

/* ---------------- printf → UART2 ---------------- */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart2, &c, 1, 10);
    return ch;
}

/* ---------------- 공통 ---------------- */
static volatile uint32_t ms_tick = 0;        // TIM2가 1 ms마다 올림
static volatile uint8_t  btn_flag = 0;
static uint32_t btn_last_ms = 0;
static uint8_t  mode = 0;                    // 0 초음파, 1 엔코더, 2 모터
static uint8_t  lcd_ok = 0;

static inline uint32_t us_now(void) { return __HAL_TIM_GET_COUNTER(&htim5); }
static void delay_us(uint32_t us) { uint32_t t0 = us_now(); while ((us_now() - t0) < us) {} }

static void lcd_line(uint8_t row, const char *s)
{
    if (!lcd_ok) return;
    char buf[17];
    snprintf(buf, sizeof buf, "%-16s", s);   // 16칸을 공백으로 채워서 이전 글자 지움
    LCD_Cursor(row, 0);
    LCD_String(buf);
}

/* ---------------- 초음파 (EXTI 양쪽 엣지 + TIM5) ---------------- */
typedef struct {
    GPIO_TypeDef *trig_port; uint16_t trig_pin;
    uint16_t echo_pin;
    volatile uint32_t t_rise;
    volatile uint32_t width_us;   // 0 = 아직 없음
    volatile uint8_t  done;
} Sonar;

static Sonar sonar[3] = {
    { US_TRIG_F_GPIO_Port, US_TRIG_F_Pin, US_ECHO_F_Pin, 0, 0, 0 },   // 앞  : PC0 / PA10
    { US_TRIG_L_GPIO_Port, US_TRIG_L_Pin, US_ECHO_L_Pin, 0, 0, 0 },   // 왼  : PC1 / PB4
    { US_TRIG_R_GPIO_Port, US_TRIG_R_Pin, US_ECHO_R_Pin, 0, 0, 0 },   // 오른: PC2 / PB5
};
static GPIO_TypeDef * const echo_port[3] = { US_ECHO_F_GPIO_Port, US_ECHO_L_GPIO_Port, US_ECHO_R_GPIO_Port };
static uint8_t  sonar_idx = 0;
static uint32_t sonar_start_ms = 0;
static int      dist_cm[3] = { -1, -1, -1 };   // -1 = 응답 없음

static void sonar_trigger(uint8_t i)
{
    sonar[i].done = 0;
    sonar[i].width_us = 0;
    HAL_GPIO_WritePin(sonar[i].trig_port, sonar[i].trig_pin, GPIO_PIN_SET);
    delay_us(12);                                  // 10 us 이상
    HAL_GPIO_WritePin(sonar[i].trig_port, sonar[i].trig_pin, GPIO_PIN_RESET);
}

// 센서 3개를 60 ms 간격으로 한 개씩 차례대로 (서로 소리 간섭 방지)
static void sonar_task(void)
{
    if (HAL_GetTick() - sonar_start_ms < 60) return;
    Sonar *s = &sonar[sonar_idx];
    dist_cm[sonar_idx] = s->done ? (int)(s->width_us / 58u) : -1;
    sonar_idx = (sonar_idx + 1) % 3;
    sonar_start_ms = HAL_GetTick();
    sonar_trigger(sonar_idx);
}

/* ---------------- 모터 ---------------- */
// ch 0 = A (ENA/IN1/IN2), ch 1 = B (ENB/IN3/IN4), dir +1 / -1 / 0(정지), duty 0~999
static void motor_set(uint8_t ch, int dir, uint16_t duty)
{
    GPIO_TypeDef *pa = ch ? MOT_IN3_GPIO_Port : MOT_IN1_GPIO_Port;
    uint16_t      a  = ch ? MOT_IN3_Pin       : MOT_IN1_Pin;
    GPIO_TypeDef *pb = ch ? MOT_IN4_GPIO_Port : MOT_IN2_GPIO_Port;
    uint16_t      b  = ch ? MOT_IN4_Pin       : MOT_IN2_Pin;
    HAL_GPIO_WritePin(pa, a, dir > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pb, b, dir < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, ch ? TIM_CHANNEL_4 : TIM_CHANNEL_3, dir ? duty : 0);
}
static void motors_off(void) { motor_set(0, 0, 0); motor_set(1, 0, 0); }

static inline int16_t enc_l(void) { return (int16_t)__HAL_TIM_GET_COUNTER(&htim1); }
// 오른 바퀴는 왼 바퀴와 반대 방향으로 달려 있어서 엔코더 부호가 반대 → 뒤집어서 같은 방향이면 같은 부호가 되게 함
static inline int16_t enc_r(void) { return (int16_t)(-(int16_t)__HAL_TIM_GET_COUNTER(&htim4)); }

/* ---------------- 인터럽트 콜백 ---------------- */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        ms_tick++;
        if (ms_tick % (lcd_ok ? 500u : 100u) == 0) HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);  // LCD 못 찾으면 빠르게 깜빡
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BTN_START_Pin) {
        uint32_t now = HAL_GetTick();
        if (now - btn_last_ms > 250) { btn_flag = 1; btn_last_ms = now; }   // 채터링 무시
        return;
    }
    for (int i = 0; i < 3; i++) {
        if (GPIO_Pin != sonar[i].echo_pin) continue;
        if (HAL_GPIO_ReadPin(echo_port[i], GPIO_Pin) == GPIO_PIN_SET) {
            sonar[i].t_rise = us_now();                     // 올라감: 시작 시각
        } else {
            sonar[i].width_us = us_now() - sonar[i].t_rise; // 내려감: 폭 = 왕복 시간
            sonar[i].done = 1;
        }
    }
}

/* ---------------- 테스트 화면 ---------------- */
static void show_mode_title(void)
{
    static const char *title[3] = { "0 SONAR F/L/R", "1 ENCODER", "2 MOTOR (LIFT!)" };
    if (lcd_ok) LCD_Clear();
    lcd_line(0, title[mode]);
    printf("\r\n===== TEST %s =====\r\n", title[mode]);
}

static void test_sonar(void)
{
    static uint32_t last = 0;
    sonar_task();
    if (HAL_GetTick() - last < 250) return;
    last = HAL_GetTick();
    char b[20];
    char f[5], l[5], r[5];
    #define CM(x, out) do { if ((x) < 0 || (x) > 400) strcpy(out, "---"); else snprintf(out, sizeof out, "%3d", (x)); } while (0)
    CM(dist_cm[0], f); CM(dist_cm[1], l); CM(dist_cm[2], r);
    snprintf(b, sizeof b, "F%s L%s R%s", f, l, r);
    lcd_line(1, b);
    printf("SONAR cm  F=%s  L=%s  R=%s\r\n", f, l, r);
}

static void test_encoder(void)
{
    static uint32_t last = 0;
    if (HAL_GetTick() - last < 200) return;
    last = HAL_GetTick();
    char b[20];
    snprintf(b, sizeof b, "L%6d R%6d", enc_l(), enc_r());
    lcd_line(1, b);
    printf("ENC  L=%6d  R=%6d\r\n", enc_l(), enc_r());
}

// 모터 시험: 버튼으로 들어오면 한 번 실행하고 결과를 띄움
static void test_motor_once(void)
{
    static const char *chn[2] = { "A(ENA,IN1/IN2)", "B(ENB,IN3/IN4)" };
    char res[2][8];
    printf("Lift the wheels off the floor. Start in 2 s\r\n");
    lcd_line(1, "lift wheels..");
    HAL_Delay(2000);
    for (uint8_t ch = 0; ch < 2; ch++) {
        int dl[2], dr[2];
        for (int k = 0; k < 2; k++) {
            int dir = k ? -1 : +1;
            int16_t l0 = enc_l(), r0 = enc_r();
            char b[20]; snprintf(b, sizeof b, "%c %s", ch ? 'B' : 'A', dir > 0 ? "FWD" : "REV");
            lcd_line(1, b);
            motor_set(ch, dir, 600);          // 60 %
            HAL_Delay(1500);
            motor_set(ch, 0, 0);
            HAL_Delay(400);
            dl[k] = (int16_t)(enc_l() - l0);
            dr[k] = (int16_t)(enc_r() - r0);
            printf("%s %s : ENC_L %+d, ENC_R %+d\r\n", chn[ch], dir > 0 ? "FWD" : "REV", dl[k], dr[k]);
        }
        // 판정: 더 많이 움직인 쪽 = 이 채널에 연결된 바퀴
        int al = (dl[0] < 0 ? -dl[0] : dl[0]), ar = (dr[0] < 0 ? -dr[0] : dr[0]);
        if (al < 20 && ar < 20) {
            snprintf(res[ch], sizeof res[ch], "%c:none", ch ? 'B' : 'A');
            printf("  -> %s: no encoder change. Check battery/switch, OUT terminals, ENA/ENB jumpers removed, encoder VCC/GND\r\n", chn[ch]);
        } else {
            char side = (al > ar) ? 'L' : 'R';
            int  d    = (al > ar) ? dl[0] : dr[0];
            snprintf(res[ch], sizeof res[ch], "%c:%c%c", ch ? 'B' : 'A', side, d > 0 ? '+' : '-');
            printf("  -> %s drives the %s wheel, encoder %s on FWD\r\n", chn[ch], side == 'L' ? "LEFT" : "RIGHT", d > 0 ? "counts UP (+)" : "counts DOWN (-)");
            if ((dl[0] > 0) == (dl[1] > 0) && (dr[0] > 0) == (dr[1] > 0))
                printf("  !! FWD and REV gave the same sign: one IN pin may be loose\r\n");
        }
    }
    char b[20]; snprintf(b, sizeof b, "%s %s", res[0], res[1]);
    lcd_line(1, b);
    printf("RESULT: %s  %s   (L/R = wheel that moved, +/- = encoder sign on FWD)\r\n", res[0], res[1]);
    printf("Press B1 to go back to the sonar test.\r\n");
}

/* ---------------- I2C 스캔 ---------------- */
// PCF8574(0x20~0x27) 또는 PCF8574A(0x38~0x3F) 주소를 찾으면 그 주소로 LCD를 씀
static void i2c_scan(void)
{
    printf("I2C1 scan:");
    int found = 0;
    for (uint8_t a = 1; a < 128; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 3, 10) == HAL_OK) {
            printf(" 0x%02X", a); found++;
            if (!lcd_ok && ((a >= 0x20 && a <= 0x27) || (a >= 0x38 && a <= 0x3F))) {
                LCD_SetAddress(a); lcd_ok = 1;
            }
        }
    }
    if (!found) printf(" none -> check LCD SDA(PB9) SCL(PB8) 5V GND, and SDA/SCL not swapped");
    else if (!lcd_ok) printf("  -> no PCF8574 address found");
    printf("\r\n");
}

/* ---------------- 진입점 ---------------- */
void HwTest_Init(void)
{
    HAL_TIM_Base_Start(&htim5);                       // 1 us 카운터
    HAL_TIM_Base_Start_IT(&htim2);                    // 1 ms 인터럽트 (LD2 깜빡임)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);         // ENA
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);         // ENB
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);   // 왼 엔코더
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);   // 오른 엔코더
    motors_off();

    printf("\r\n\r\nMZ-S hardware test (B1 button = next test)\r\n");
    HAL_Delay(100);                                   // LCD 전원 안정화
    i2c_scan();
    if (lcd_ok) { LCD_Init(&hi2c1); LCD_BacklightOn(); }
    show_mode_title();
}

void HwTest_Loop(void)
{
    if (btn_flag) {
        btn_flag = 0;
        motors_off();
        mode = (mode + 1) % 3;
        show_mode_title();
        if (mode == 2) test_motor_once();
    }
    switch (mode) {
    case 0: test_sonar();   break;
    case 1: test_encoder(); break;
    default: break;        // 모터 결과는 버튼 누를 때까지 화면에 남김
    }
}

#endif /* HW_TEST_OLD */
