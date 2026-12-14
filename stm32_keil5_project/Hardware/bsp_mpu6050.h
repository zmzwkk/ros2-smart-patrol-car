#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include "stm32f10x.h"

/*
 * MPU6050 软件 I2C 接线定义 (STM32F103C6T6)
 *   VCC -> 3.3V (不要接 5V，除非模块自带 LDO)
 *   GND -> GND
 *   SCL -> PB6 (开漏输出，需模块自带上拉电阻或外部 4.7k 上拉)
 *   SDA -> PB7 (开漏输出，需模块自带上拉电阻或外部 4.7k 上拉)
 *   AD0 -> GND (7位地址 0x68, 写 0xD0, 读 0xD1)
 */

#define MPU6050_ADDR_WRITE      0xD0
#define MPU6050_ADDR_READ       0xD1

#define MPU6050_REG_SMPLRT_DIV  0x19
#define MPU6050_REG_CONFIG      0x1A
#define MPU6050_REG_GYRO_CFG    0x1B
#define MPU6050_REG_ACCEL_CFG   0x1C
#define MPU6050_REG_ACCEL_XOUT  0x3B
#define MPU6050_REG_PWR_MGMT_1  0x6B
#define MPU6050_REG_WHO_AM_I    0x75

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} MPU6050_RawData_t;

uint8_t MPU6050_Init(void);
uint8_t MPU6050_ReadRaw(MPU6050_RawData_t *data);

#endif /* __BSP_MPU6050_H */
