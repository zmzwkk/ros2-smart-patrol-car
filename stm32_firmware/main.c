#include "stm32f10x.h"
#include "bsp_motor.h"
#include "bsp_usart.h"
#include "bsp_mpu6050.h"

/* 1ms 系统滴答计数器 */
static volatile uint32_t g_ms_ticks = 0;

/* 超时急停阈值: 超过 500ms 未收到树莓派速度指令则自动停车 */
#define CMD_TIMEOUT_MS  500

void SysTick_Handler(void)
{
    g_ms_ticks++;
}

static void SysTick_Init_1ms(void)
{
    /* SystemCoreClock 默认 72MHz */
    SysTick_Config(SystemCoreClock / 1000);
}

int main(void)
{
    uint32_t last_cmd_time = 0;
    uint32_t last_fb_time  = 0;
    int16_t cur_vx  = 0;
    int16_t cur_vth = 0;
    uint8_t mpu_ok  = 0;
    MPU6050_RawData_t imu_raw = {0, 0, 0, 0, 0, 0};

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Init_1ms();

    Motor_Init();
    USART1_Init_Config(115200);
    Motor_Stop();

    /* 初始化 MPU6050；若未接好也不阻塞底盘串口控制 */
    mpu_ok = (MPU6050_Init() == 0) ? 1 : 0;

    while (1) {
        /* 1. 处理树莓派下发的最新速度指令 */
        if (g_robot_cmd.updated) {
            g_robot_cmd.updated = 0;
            cur_vx  = g_robot_cmd.vx_mm_s;
            cur_vth = g_robot_cmd.vth_mrad_s;
            last_cmd_time = g_ms_ticks;

            Motor_SetVelocity(cur_vx, cur_vth);
        }

        /* 2. 通信超时安全急停 */
        if ((g_ms_ticks - last_cmd_time) > CMD_TIMEOUT_MS) {
            if (cur_vx != 0 || cur_vth != 0) {
                cur_vx  = 0;
                cur_vth = 0;
                Motor_Stop();
            }
        }

        /* 3. 每 20ms (50Hz) 采样 MPU6050 并向树莓派回传遥测帧 */
        if ((g_ms_ticks - last_fb_time) >= 20) {
            last_fb_time = g_ms_ticks;
            if (mpu_ok) {
                if (MPU6050_ReadRaw(&imu_raw) != 0) {
                    imu_raw.ax = 0; imu_raw.ay = 0; imu_raw.az = 0;
                    imu_raw.gx = 0; imu_raw.gy = 0; imu_raw.gz = 0;
                }
            }
            USART1_SendTelemetry(cur_vx, cur_vth, &imu_raw);
        }
    }
}
