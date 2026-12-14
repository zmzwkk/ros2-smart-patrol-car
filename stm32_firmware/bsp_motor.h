#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#include "stm32f10x.h"

/*
 * 硬件接线定义 (STM32F103C6T6 + 1片 L298N 驱动 4个无编码器 TT 马达)
 *
 * 左侧两轮并联 -> L298N OUT1 / OUT2
 * 右侧两轮并联 -> L298N OUT3 / OUT4
 *
 * PWM 调速 (TIM2, 9kHz, ARR=1000):
 *   PA1  (TIM2_CH2) -> L298N ENA (左侧使能/PWM)
 *   PA0  (TIM2_CH1) -> L298N ENB (右侧使能/PWM)
 *
 * 方向控制 (GPIOB):
 *   PB12 -> L298N IN1 (左轮方向1)
 *   PB13 -> L298N IN2 (左轮方向2)
 *   PB14 -> L298N IN3 (右轮方向1)
 *   PB15 -> L298N IN4 (右轮方向2)
 *
 * 注意: L298N 的 GND 必须与 STM32 的 GND 共地!
 */

#define MOTOR_PWM_MAX       1000    /* TIM2 自动重装值 (满占空比) */
#define MOTOR_PWM_DEADZONE  320     /* TT 马达+L298N 起转死区补偿 (约 32% 占空比，按实测微调) */

/* 小车物理参数 (请按实际小车测量修改) */
#define WHEEL_BASE_M        0.16f   /* 左右轮距 (米), 例如 16cm */
#define MAX_WHEEL_SPEED_MPS 0.50f   /* 满 PWM 时估算单轮最大线速度 (m/s), 按实测标定 */

void Motor_Init(void);
void Motor_SetPWM(int16_t left_pwm, int16_t right_pwm);
void Motor_SetVelocity(int16_t vx_mm_s, int16_t vth_mrad_s);
void Motor_Stop(void);

#endif /* __BSP_MOTOR_H */
