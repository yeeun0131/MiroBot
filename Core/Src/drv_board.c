/*
 * drv_board.c — 1층: 보드 공통 (타이머 시작, 1 ms 틱, 콜백, UART printf, 버튼, LCD)
 */
#include "main.h"
#include "drv.h"
#include "lcd.h"
#include "hw_test.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern I2C_HandleTypeDef  hi2c1;
extern TIM_HandleTypeDef  htim1, htim2, htim3, htim4, htim5;
extern UART_HandleTypeDef huart2;

static volatile uint32_t ms_tick;
static void (*volatile ctrl_hook)(void);
static uint8_t lcd_ok;

/* ---------- 실행 시간 통계 (측정 모드) ---------- */
static LoopStats isr_st;

void Stat_Add(LoopStats *st, uint32_t cyc)
{
    uint32_t b = cyc / 100u;                  // 1 µs 칸
    st->n++; st->sum_cyc += cyc;
    if (cyc > st->max_cyc) st->max_cyc = cyc;
    st->hist[b < 63u ? b : 63u]++;
}
uint32_t Board_Cycles(void) { return DWT->CYCCNT; }
void Board_IsrStats(LoopStats *out) { __disable_irq(); *out = isr_st; __enable_irq(); }
void Board_IsrStatsReset(void)      { __disable_irq(); memset(&isr_st, 0, sizeof isr_st); __enable_irq(); }

/* ---------- printf → UART2 (ST-LINK 가상 COM, 115200) ---------- */
#if !HW_TEST_OLD                 // 처음 부품 테스트(hw_test_old.c)는 같은 함수를 자기가 가짐
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart2, &c, 1, 10);
    FlashLog_Put(c);
    return ch;
}
#endif

/* ---------- 플래시 로그: 섹터 5~7 (링커에서 코드는 앞 128 KB 로 막아 둠) ---------- */
#define FLOG_START 0x08020000u
#define FLOG_END   0x08080000u
static uint32_t flog_wp;                 // 다음에 쓸 주소 (0 = 아직 안 찾음)
static uint32_t flog_word;               // 4글자 모아서 한 워드로 씀
static uint8_t  flog_n, flog_on, flog_full;

static void flog_find(void)              // 처음 쓰기 전에 빈 자리(0xFFFFFFFF) 찾기
{
    if (flog_wp) return;
    uint32_t a = FLOG_START;
    while (a < FLOG_END && *(volatile uint32_t *)a != 0xFFFFFFFFu) a += 4;
    flog_wp = a;
    flog_full = (a >= FLOG_END);
}
static void flog_flush(void)             // 모은 글자를 한 워드로 (모자란 칸은 '\0', 덤프할 때 건너뜀)
{
    if (!flog_n) return;
    if (flog_wp >= FLOG_END) flog_full = 1;
    else {
        HAL_FLASH_Unlock();
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                               FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, flog_wp, flog_word);   // 약 16 µs
        HAL_FLASH_Lock();
        flog_wp += 4;
    }
    flog_word = 0; flog_n = 0;
}
void FlashLog_Put(uint8_t c)
{
    if (!flog_on || flog_full) return;
    flog_word |= (uint32_t)c << (8 * flog_n);
    if (++flog_n == 4) flog_flush();
}
void FlashLog_Write(const char *s)
{
    flog_find();
    uint8_t was = flog_on;
    flog_on = 1;
    while (*s) FlashLog_Put((uint8_t)*s++);
    flog_flush();
    flog_on = was;
}
void FlashLog_Start(void) { flog_find(); flog_word = 0; flog_n = 0; flog_on = 1; }
void FlashLog_Stop(void)
{
    flog_flush(); flog_on = 0;
    if (flog_full) printf("#LOG FULL\r\n");
}
uint8_t  FlashLog_Full(void) { flog_find(); return flog_full; }
uint32_t FlashLog_Used(void) { flog_find(); return flog_wp - FLOG_START; }
uint32_t FlashLog_Size(void) { return FLOG_END - FLOG_START; }
void FlashLog_Dump(void)
{
    flog_find(); flog_on = 0;
    for (uint32_t a = FLOG_START; a < flog_wp; a++) {
        uint8_t c = *(volatile uint8_t *)a;
        if (c) HAL_UART_Transmit(&huart2, &c, 1, 10);
    }
    printf("#DUMP END %lu bytes\r\n", (unsigned long)(flog_wp - FLOG_START));
}
void FlashLog_Erase(void)                // 섹터 5(128K)+6+7 → 약 3~6초. 모터 꺼진 상태에서만 부를 것
{
    Motor_Off();
    FLASH_EraseInitTypeDef e = { 0 };
    uint32_t err = 0;
    e.TypeErase = FLASH_TYPEERASE_SECTORS;
    e.Sector = FLASH_SECTOR_5;
    e.NbSectors = 3;
    e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    flog_on = 0;
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    HAL_FLASHEx_Erase(&e, &err);
    HAL_FLASH_Lock();
    flog_wp = 0; flog_full = 0;
    flog_find();
}

/* ---------- 버튼: 1 ms마다 핀을 읽어서 짧게/길게 판정 ---------- */
#define BTN_SHORT_MIN_MS 30
#define BTN_LONG_MS      800
static volatile uint16_t btn_held;      // 누르고 있는 ms
static volatile uint8_t  btn_event;     // BtnEvent
static volatile uint8_t  btn_long_sent;

static void button_tick(void)
{
    uint8_t down = HAL_GPIO_ReadPin(BTN_START_GPIO_Port, BTN_START_Pin) == GPIO_PIN_RESET;  // B1은 누르면 0
    if (down) {
        if (btn_held < 60000) btn_held++;
        if (btn_held >= BTN_LONG_MS && !btn_long_sent) { btn_event = BTN_LONG; btn_long_sent = 1; }
    } else {
        if (btn_held >= BTN_SHORT_MIN_MS && !btn_long_sent) btn_event = BTN_SHORT;
        btn_held = 0; btn_long_sent = 0;
    }
}

BtnEvent Button_Get(void)
{
    BtnEvent e = (BtnEvent)btn_event;
    btn_event = BTN_NONE;
    return e;
}
void Button_Clear(void) { btn_event = BTN_NONE; }

/* ---------- 인터럽트 콜백 (프로젝트에 이 두 함수는 여기 하나만 있어야 함) ---------- */
#if !HW_TEST_OLD
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2) return;      // TIM2 = 1 ms
    uint32_t c0 = DWT->CYCCNT;                // 실행 시간 재기 (측정 모드)
    ms_tick++;
    Encoder_Tick();
    Sonar_Tick();
    button_tick();
    if (ctrl_hook) ctrl_hook();               // motion 제어
    if (ms_tick % (lcd_ok ? 500u : 100u) == 0) HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);  // 살아있음 표시
    Stat_Add(&isr_st, DWT->CYCCNT - c0);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BTN_START_Pin) return;    // 버튼은 틱에서 읽음
    Sonar_EchoIsr(GPIO_Pin);
}
#endif /* !HW_TEST_OLD */

/* ---------- 공통 ---------- */
uint32_t Board_Ms(void) { return ms_tick; }
void Board_SetCtrlHook(void (*fn)(void)) { ctrl_hook = fn; }
void Board_DelayMs(uint32_t ms) { uint32_t t0 = ms_tick; while (ms_tick - t0 < ms) {} }

/* ---------- LCD ---------- */
uint8_t Lcd_Ok(void) { return lcd_ok; }
void Lcd_Clear(void) { if (lcd_ok) LCD_Clear(); }

void Lcd_Line(uint8_t row, const char *fmt, ...)
{
    if (!lcd_ok) return;
    char t[24], b[17];
    va_list ap; va_start(ap, fmt); vsnprintf(t, sizeof t, fmt, ap); va_end(ap);
    snprintf(b, sizeof b, "%-16.16s", t);    // 16칸에 맞춰 자르고 공백 채움 (이전 글자 지움)
    LCD_Cursor(row, 0);
    LCD_String(b);
}

// PCF8574(0x20~0x27) / PCF8574A(0x38~0x3F) 주소 자동 찾기
static void lcd_find(void)
{
    for (uint8_t a = 0x20; a < 0x40; a++) {
        if (a > 0x27 && a < 0x38) continue;
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 3, 10) == HAL_OK) {
            LCD_SetAddress(a); lcd_ok = 1;
            printf("LCD at 0x%02X\r\n", a);
            return;
        }
    }
    printf("LCD not found (check SDA PB9, SCL PB8, 5V)\r\n");
}

void Board_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // DWT 사이클 카운터 켜기 (실행 시간 측정)
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    HAL_TIM_Base_Start(&htim5);                       // 1 us 카운터 (초음파)
    Motor_SetPwmKhz(5);                               // PWM 20 kHz → 5 kHz (L298N은 느려서 높은 주파수에서 힘이 빠짐)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);         // ENA
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);         // ENB
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);   // 왼 엔코더
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);   // 오른 엔코더
    Motor_Off();
    HAL_TIM_Base_Start_IT(&htim2);                    // 1 ms 틱 (마지막에 시작)
    HAL_Delay(100);                                   // LCD 전원 안정화
    lcd_find();
    if (lcd_ok) { LCD_Init(&hi2c1); LCD_BacklightOn(); }
}
