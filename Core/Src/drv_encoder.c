/*
 * drv_encoder.c — 1층: 엔코더 2개 (TIM1 = PA8/PA9, TIM4 = PB6/PB7)
 * 어느 쪽이 왼바퀴인지, 부호는 robot_cfg.h 의 ENC_SWAP_LR / ENC_L_SIGN / ENC_R_SIGN
 * 하드웨어 카운터는 16비트라 금방 넘침 → 1 ms마다 변화량을 32비트에 더함
 */
#include "main.h"
#include "drv.h"
#include "robot_cfg.h"

extern TIM_HandleTypeDef htim1, htim4;

#if ENC_SWAP_LR
#define TIM_L htim4
#define TIM_R htim1
#else
#define TIM_L htim1
#define TIM_R htim4
#endif

static uint16_t last_l, last_r;
static volatile int32_t acc_l, acc_r;

void Encoder_Tick(void)
{
    uint16_t l = (uint16_t)__HAL_TIM_GET_COUNTER(&TIM_L);
    uint16_t r = (uint16_t)__HAL_TIM_GET_COUNTER(&TIM_R);
    acc_l += ENC_L_SIGN * (int16_t)(l - last_l);    // 넘침이 있어도 int16 차이는 맞음
    acc_r += ENC_R_SIGN * (int16_t)(r - last_r);
    last_l = l; last_r = r;
}

int32_t Encoder_L(void) { return acc_l; }
int32_t Encoder_R(void) { return acc_r; }
