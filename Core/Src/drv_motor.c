/*
 * drv_motor.c — 1층: L298N 모터 2개. 바퀴 기준(왼/오른)으로 부호 있는 duty를 받음
 * 채널·방향 맞추기는 robot_cfg.h 의 MOTOR_* 값
 */
#include "main.h"
#include "drv.h"
#include "robot_cfg.h"

extern TIM_HandleTypeDef htim3;   // CH3 = ENA(PB0), CH4 = ENB(PB1), ARR 999

// ch 0 = A (IN1/IN2, ENA), ch 1 = B (IN3/IN4, ENB)
static void channel_set(uint8_t ch, int duty)
{
    GPIO_TypeDef *pa = ch ? MOT_IN3_GPIO_Port : MOT_IN1_GPIO_Port;
    uint16_t      a  = ch ? MOT_IN3_Pin       : MOT_IN1_Pin;
    GPIO_TypeDef *pb = ch ? MOT_IN4_GPIO_Port : MOT_IN2_GPIO_Port;
    uint16_t      b  = ch ? MOT_IN4_Pin       : MOT_IN2_Pin;
    if (duty > 999)  duty = 999;
    if (duty < -999) duty = -999;
    HAL_GPIO_WritePin(pa, a, duty > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(pb, b, duty < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, ch ? TIM_CHANNEL_4 : TIM_CHANNEL_3, (uint32_t)(duty < 0 ? -duty : duty));
}

void Motor_Set(int left, int right)
{
    channel_set(MOTOR_L_CH, MOTOR_L_SIGN * left);
    channel_set(MOTOR_R_CH, MOTOR_R_SIGN * right);
}

void Motor_Off(void) { channel_set(0, 0); channel_set(1, 0); }

// PWM 주파수 = 100 MHz / (PSC+1) / 1000. PSC = 100/kHz - 1 (5 kHz → 19, 20 kHz → 4)
static int pwm_khz = 5;
void Motor_SetPwmKhz(int khz)
{
    if (khz != 5 && khz != 10 && khz != 20 && khz != 25) return;
    pwm_khz = khz;
    __HAL_TIM_SET_PRESCALER(&htim3, (uint32_t)(100 / khz - 1));
    HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE);   // 새 분주비 바로 적용
}
int Motor_PwmKhz(void) { return pwm_khz; }
