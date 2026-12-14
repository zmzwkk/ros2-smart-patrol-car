#include "bsp_mpu6050.h"

#define MPU_I2C_PORT        GPIOB
#define MPU_I2C_SCL_PIN     GPIO_Pin_6
#define MPU_I2C_SDA_PIN     GPIO_Pin_7

#define MPU_SCL_H()         GPIO_SetBits(MPU_I2C_PORT, MPU_I2C_SCL_PIN)
#define MPU_SCL_L()         GPIO_ResetBits(MPU_I2C_PORT, MPU_I2C_SCL_PIN)
#define MPU_SDA_H()         GPIO_SetBits(MPU_I2C_PORT, MPU_I2C_SDA_PIN)
#define MPU_SDA_L()         GPIO_ResetBits(MPU_I2C_PORT, MPU_I2C_SDA_PIN)
#define MPU_SDA_READ()      GPIO_ReadInputDataBit(MPU_I2C_PORT, MPU_I2C_SDA_PIN)

/* 72MHz 主频下的微秒级软件延时，不占用硬件定时器 */
static void mpu_delay_us(uint32_t us)
{
    volatile uint32_t count;
    while (us--) {
        count = 8;
        while (count--) {
            __NOP();
        }
    }
}

static void i2c_start(void)
{
    MPU_SDA_H();
    MPU_SCL_H();
    mpu_delay_us(4);
    MPU_SDA_L();
    mpu_delay_us(4);
    MPU_SCL_L();
}

static void i2c_stop(void)
{
    MPU_SCL_L();
    MPU_SDA_L();
    mpu_delay_us(4);
    MPU_SCL_H();
    mpu_delay_us(4);
    MPU_SDA_H();
    mpu_delay_us(4);
}

/* 等待从机应答: 返回 0 表示收到 ACK, 1 表示 NACK/超时 */
static uint8_t i2c_wait_ack(void)
{
    uint8_t timeout = 0;
    MPU_SDA_H();
    mpu_delay_us(2);
    MPU_SCL_H();
    mpu_delay_us(2);
    while (MPU_SDA_READ()) {
        timeout++;
        if (timeout > 200) {
            i2c_stop();
            return 1;
        }
        mpu_delay_us(1);
    }
    MPU_SCL_L();
    mpu_delay_us(2);
    return 0;
}

static void i2c_send_ack(uint8_t ack)
{
    MPU_SCL_L();
    if (ack) {
        MPU_SDA_L(); /* ACK */
    } else {
        MPU_SDA_H(); /* NACK */
    }
    mpu_delay_us(2);
    MPU_SCL_H();
    mpu_delay_us(4);
    MPU_SCL_L();
}

static void i2c_send_byte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8; i++) {
        MPU_SCL_L();
        if (byte & 0x80) {
            MPU_SDA_H();
        } else {
            MPU_SDA_L();
        }
        byte <<= 1;
        mpu_delay_us(2);
        MPU_SCL_H();
        mpu_delay_us(4);
    }
    MPU_SCL_L();
}

static uint8_t i2c_read_byte(uint8_t send_ack)
{
    uint8_t data = 0;
    MPU_SDA_H(); /* 释放 SDA 由从机驱动 */
    for (uint8_t i = 0; i < 8; i++) {
        MPU_SCL_L();
        mpu_delay_us(4);
        MPU_SCL_H();
        data <<= 1;
        if (MPU_SDA_READ()) {
            data |= 0x01;
        }
        mpu_delay_us(2);
    }
    MPU_SCL_L();
    i2c_send_ack(send_ack);
    return data;
}

static uint8_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    i2c_start();
    i2c_send_byte(MPU6050_ADDR_WRITE);
    if (i2c_wait_ack()) return 1;
    i2c_send_byte(reg);
    if (i2c_wait_ack()) return 1;
    i2c_send_byte(val);
    if (i2c_wait_ack()) return 1;
    i2c_stop();
    return 0;
}

static uint8_t mpu_read_reg(uint8_t reg, uint8_t *val)
{
    i2c_start();
    i2c_send_byte(MPU6050_ADDR_WRITE);
    if (i2c_wait_ack()) return 1;
    i2c_send_byte(reg);
    if (i2c_wait_ack()) return 1;

    i2c_start();
    i2c_send_byte(MPU6050_ADDR_READ);
    if (i2c_wait_ack()) return 1;
    *val = i2c_read_byte(0); /* NACK 结束单字节读取 */
    i2c_stop();
    return 0;
}

static uint8_t mpu_read_burst(uint8_t start_reg, uint8_t *buf, uint8_t len)
{
    i2c_start();
    i2c_send_byte(MPU6050_ADDR_WRITE);
    if (i2c_wait_ack()) return 1;
    i2c_send_byte(start_reg);
    if (i2c_wait_ack()) return 1;

    i2c_start();
    i2c_send_byte(MPU6050_ADDR_READ);
    if (i2c_wait_ack()) return 1;

    for (uint8_t i = 0; i < len; i++) {
        buf[i] = i2c_read_byte((i < (len - 1)) ? 1 : 0);
    }
    i2c_stop();
    return 0;
}

uint8_t MPU6050_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint8_t who_am_i = 0;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* 开漏输出，读写均无需切换方向 */
    GPIO_InitStructure.GPIO_Pin   = MPU_I2C_SCL_PIN | MPU_I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_I2C_PORT, &GPIO_InitStructure);

    MPU_SCL_H();
    MPU_SDA_H();
    mpu_delay_us(1000);

    if (mpu_read_reg(MPU6050_REG_WHO_AM_I, &who_am_i) != 0) {
        return 1;
    }
    if (who_am_i != 0x68) {
        return 1;
    }

    /* 唤醒芯片，选择 X 轴陀螺仪作为时钟源 */
    if (mpu_write_reg(MPU6050_REG_PWR_MGMT_1, 0x01) != 0) return 1;
    /* 100Hz 采样率: 1kHz / (1 + 9) */
    if (mpu_write_reg(MPU6050_REG_SMPLRT_DIV, 0x09) != 0) return 1;
    /* 数字低通滤波 DLPF=3 (约 44Hz 带宽，抑制 TT 马达高频振动) */
    if (mpu_write_reg(MPU6050_REG_CONFIG, 0x03) != 0) return 1;
    /* 陀螺仪量程 +-500 deg/s (65.5 LSB/(deg/s)) */
    if (mpu_write_reg(MPU6050_REG_GYRO_CFG, 0x08) != 0) return 1;
    /* 加速度计量程 +-2g (16384 LSB/g) */
    if (mpu_write_reg(MPU6050_REG_ACCEL_CFG, 0x00) != 0) return 1;

    return 0;
}

uint8_t MPU6050_ReadRaw(MPU6050_RawData_t *data)
{
    uint8_t buf[14];
    if (mpu_read_burst(MPU6050_REG_ACCEL_XOUT, buf, 14) != 0) {
        return 1;
    }

    data->ax = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    data->ay = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    data->az = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    /* buf[6..7] 为芯片温度，跳过 */
    data->gx = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    data->gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    data->gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    return 0;
}
