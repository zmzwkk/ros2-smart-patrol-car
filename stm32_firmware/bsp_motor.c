#include "bsp_motor.h"

/* 限幅辅助函数 */
static int16_t clamp_i16(int16_t val, int16_t min_v, int16_t max_v)
{
    if (val > max_v) return max_v;
    if (val < min_v) return min_v;
    return val;
}

/* 死区补偿：将 [1..1000] 线性映射到 [DEADZONE..1000] */
static uint16_t apply_deadzone(int16_t abs_pwm)
{
    if (abs_pwm <= 15) {
        return 0;
    }
    if (abs_pwm > MOTOR_PWM_MAX) {
        abs_pwm = MOTOR_PWM_MAX;
    }
    return (uint16_t)(MOTOR_PWM_DEADZONE +
           ((uint32_t)abs_pwm * (MOTOR_PWM_MAX - MOTOR_PWM_DEADZONE)) / MOTOR_PWM_MAX);
}

void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    /* 1. 开启时钟: GPIOA, GPIOB, AFIO (APB2) 与 TIM2 (APB1) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 2. 配置方向引脚 PB12, PB13, PB14, PB15 为推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 初始全部拉低，确保上电不乱转 */
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);

    /* 3. 配置 PWM 引脚 PA0 (TIM2_CH1 -> ENB), PA1 (TIM2_CH2 -> ENA) 为复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 4. 配置 TIM2 时基: 72MHz / (7+1) / 1000 = 9kHz (适合 L298N 驱动，无啸叫) */
    TIM_TimeBaseStructure.TIM_Period        = MOTOR_PWM_MAX - 1;
    TIM_TimeBaseStructure.TIM_Prescaler     = 7;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    /* 5. 配置 TIM2 CH1 (PA0/ENB) & CH2 (PA1/ENA) 为 PWM1 模式 */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(TIM2, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_OC2Init(TIM2, &TIM_OCInitStructure);
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}

void Motor_SetPWM(int16_t left_pwm, int16_t right_pwm)
{
    uint16_t pwm_l, pwm_r;

    left_pwm  = clamp_i16(left_pwm,  -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
    right_pwm = clamp_i16(right_pwm, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);

    /* ---- 左侧电机方向与占空比 ---- */
    if (left_pwm > 15) {
        GPIO_SetBits(GPIOB, GPIO_Pin_12);
        GPIO_ResetBits(GPIOB, GPIO_Pin_13);
        pwm_l = apply_deadzone(left_pwm);
    } else if (left_pwm < -15) {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12);
        GPIO_SetBits(GPIOB, GPIO_Pin_13);
        pwm_l = apply_deadzone(-left_pwm);
    } else {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13);
        pwm_l = 0;
    }

    /* ---- 右侧电机方向与占空比 ---- */
    if (right_pwm > 15) {
        GPIO_SetBits(GPIOB, GPIO_Pin_14);
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);
        pwm_r = apply_deadzone(right_pwm);
    } else if (right_pwm < -15) {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);
        GPIO_SetBits(GPIOB, GPIO_Pin_15);
        pwm_r = apply_deadzone(-right_pwm);
    } else {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14 | GPIO_Pin_15);
        pwm_r = 0;
    }

    TIM_SetCompare2(TIM2, pwm_l);   /* PA1 (TIM2_CH2) -> ENA 左侧 */
    TIM_SetCompare1(TIM2, pwm_r);   /* PA0 (TIM2_CH1) -> ENB 右侧 */
}

/*
 * 四轮差速运动学逆解:
 *   vx_mm_s    : 目标线速度 (mm/s), 前进为正
 *   vth_mrad_s : 目标角速度 (mrad/s), 左转(逆时针)为正
 */
void Motor_SetVelocity(int16_t vx_mm_s, int16_t vth_mrad_s)
{
    float vx  = (float)vx_mm_s / 1000.0f;      /* m/s */
    float vth = (float)vth_mrad_s / 1000.0f;   /* rad/s */

    float v_left  = vx - (vth * WHEEL_BASE_M * 0.5f);
    float v_right = vx + (vth * WHEEL_BASE_M * 0.5f);

    int16_t pwm_l = (int16_t)((v_left  / MAX_WHEEL_SPEED_MPS) * MOTOR_PWM_MAX);
    int16_t pwm_r = (int16_t)((v_right / MAX_WHEEL_SPEED_MPS) * MOTOR_PWM_MAX);

    /* 若左右马达实际转向相反，可在此处对 pwm_l 或 pwm_r 取反 */
    Motor_SetPWM(pwm_l, pwm_r);
}

void Motor_Stop(void)
{
    Motor_SetPWM(0, 0);
}
