#ifndef __BSP_USART_H
#define __BSP_USART_H

#include "stm32f10x.h"
#include "bsp_mpu6050.h"

/*
 * 下行控制帧 (树莓派 -> STM32, 8 字节定长, 115200 8N1):
 *   Byte 0: 0xAA (帧头1)
 *   Byte 1: 0x55 (帧头2)
 *   Byte 2..3: vx_mm_s (int16_t 大端, mm/s)
 *   Byte 4..5: vth_mrad_s (int16_t 大端, mrad/s)
 *   Byte 6: checksum = sum(Byte2..Byte5) & 0xFF
 *   Byte 7: 0x0D (帧尾)
 *
 * 上行遥测帧 (STM32 -> 树莓派, 20 字节定长, 50Hz):
 *   Byte 0: 0xAA (帧头1)
 *   Byte 1: 0x56 (帧头2)
 *   Byte 2..5: vx_mm_s, vth_mrad_s (int16_t 大端)
 *   Byte 6..11: ax, ay, az (int16_t 大端, MPU6050 原始值)
 *   Byte 12..17: gx, gy, gz (int16_t 大端, MPU6050 原始值)
 *   Byte 18: checksum = sum(Byte2..Byte17) & 0xFF
 *   Byte 19: 0x0D (帧尾)
 */

#define CMD_FRAME_LEN   8
#define CMD_HEAD_0      0xAA
#define CMD_HEAD_1      0x55
#define CMD_TAIL        0x0D

#define FB_FRAME_LEN    20
#define FB_HEAD_0       0xAA
#define FB_HEAD_1       0x56
#define FB_TAIL         0x0D

typedef struct {
    int16_t vx_mm_s;
    int16_t vth_mrad_s;
    uint8_t updated;        /* 收到新有效帧时置 1 */
} RobotCmd_t;

extern volatile RobotCmd_t g_robot_cmd;

void USART1_Init_Config(uint32_t baudrate);
void USART1_SendTelemetry(int16_t vx_mm_s, int16_t vth_mrad_s, const MPU6050_RawData_t *imu);

#endif /* __BSP_USART_H */
