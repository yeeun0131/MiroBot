/*
 * drv_sonar.c — 1층: HC-SR04 3개 (TRIG PC0/PC1/PC2, ECHO PA10/PB4/PB5 EXTI 양쪽 엣지)
 * 1 ms 틱 안에서 SONAR_GAP_MS 마다 다음 센서를 쏨 → 센서 하나당 약 3 x 60 = 180 ms마다 새 값 (SONAR_GAP_MS 60 기준)
 * 거리 = 에코 폭(us) / 5.8  (mm)
 */
#include "main.h"
#include "drv.h"
#include "robot_cfg.h"

extern TIM_HandleTypeDef htim5;   // 1 us 카운터 (32비트)

typedef struct {
    GPIO_TypeDef *trig_port; uint16_t trig_pin;
    GPIO_TypeDef *echo_port; uint16_t echo_pin;
    volatile uint32_t t_rise;
    volatile uint32_t width_us;
    volatile uint8_t  done;
    volatile uint8_t  state;      // 0 = 대기, 1 = 쏨(올라감 기다림), 2 = 에코 HIGH(내려감 기다림)
    volatile int      mm;         // 최근 3개 결과의 중앙값 (-1 = 응답 없음)
    volatile uint32_t seq;
    int               hist[3];    // 최근 3개 결과 (응답 없음 = 9999)
    uint8_t           hi;
    volatile int      raw;        // 필터 전 마지막 값 (측정 모드용)
} Sonar;

static Sonar s[3] = {
    { US_TRIG_F_GPIO_Port, US_TRIG_F_Pin, US_ECHO_F_GPIO_Port, US_ECHO_F_Pin, 0, 0, 0, 0, -1, 0, { 9999, 9999, 9999 }, 0 },   // 앞
    { US_TRIG_L_GPIO_Port, US_TRIG_L_Pin, US_ECHO_L_GPIO_Port, US_ECHO_L_Pin, 0, 0, 0, 0, -1, 0, { 9999, 9999, 9999 }, 0 },   // 왼
    { US_TRIG_R_GPIO_Port, US_TRIG_R_Pin, US_ECHO_R_GPIO_Port, US_ECHO_R_Pin, 0, 0, 0, 0, -1, 0, { 9999, 9999, 9999 }, 0 },   // 오른
};
static uint8_t  cur;
static uint16_t gap;

static inline uint32_t us_now(void) { return __HAL_TIM_GET_COUNTER(&htim5); }

static int median3(int a, int b, int c)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return a > b ? a : b;
}

void Sonar_Tick(void)
{
    if (++gap < SONAR_GAP_MS) return;
    gap = 0;
    Sonar *p = &s[cur];                                        // 지난번 센서 결과 정리
    // 116 us(약 20 mm) 미만은 HC-SR04가 정확히 못 재는 거리 → "아주 가까움" 20 mm 로 (한 번 튀는 잡음은 아래 중앙값이 걸러 냄)
    int v = 9999;                                             // 응답 없음
    if (p->done && p->width_us < 25000u) v = (p->width_us < 116u) ? 20 : (int)(p->width_us * 10u / 58u);
    p->raw = (v == 9999) ? -1 : v;
    p->hist[p->hi] = v; p->hi = (uint8_t)((p->hi + 1) % 3);
    p->mm = median3(p->hist[0], p->hist[1], p->hist[2]);     // 한 번 튀는 값은 무시
    if (p->mm == 9999) p->mm = -1;
    p->state = 0;                                             // 늦게 온 엣지는 무시
    p->seq++;
    cur = (uint8_t)((cur + 1) % 3);                           // 다음 센서 쏘기
    p = &s[cur];
    p->done = 0; p->width_us = 0;
    // 쏘기 전에 ECHO가 이미 HIGH 면 (지난 소리가 아직 남음) 이번 측정은 버림
    p->state = (HAL_GPIO_ReadPin(p->echo_port, p->echo_pin) == GPIO_PIN_SET) ? 0 : 1;   // 1 = 이제부터 오는 올라감만 받음
    HAL_GPIO_WritePin(p->trig_port, p->trig_pin, GPIO_PIN_SET);
    uint32_t t0 = us_now(); while (us_now() - t0 < 12u) {}    // 10 us 이상 HIGH
    HAL_GPIO_WritePin(p->trig_port, p->trig_pin, GPIO_PIN_RESET);
}

void Sonar_EchoIsr(uint16_t pin)
{
    for (int i = 0; i < 3; i++) {
        if (pin != s[i].echo_pin) continue;
        uint32_t now = us_now();
        if (HAL_GPIO_ReadPin(s[i].echo_port, pin) == GPIO_PIN_SET) {
            if (s[i].state == 1) { s[i].t_rise = now; s[i].state = 2; }       // 쏜 뒤 첫 올라감만
        } else if (s[i].state == 2) {                                         // 올라감을 본 뒤 내려감만
            s[i].width_us = now - s[i].t_rise; s[i].done = 1; s[i].state = 0;
        }
    }
}

int      Sonar_Mm(uint8_t i)  { return s[i].mm; }
uint32_t Sonar_Seq(uint8_t i) { return s[i].seq; }
int      Sonar_RawMm(uint8_t i) { return s[i].raw; }
