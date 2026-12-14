#include "bsp_usart.h"

volatile RobotCmd_t g_robot_cmd = {0, 0, 0};

static uint8_t rx_buf[CMD_FRAME_LEN];
static uint8_t rx_idx = 0;

void USART1_Init_Config(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9: USART1_TX 复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10: USART1_RX 浮空输入 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

static void USART1_SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, ch);
}

static void put_i16_be(uint8_t *buf, int16_t val)
{
    buf[0] = (uint8_t)((val >> 8) & 0xFF);
    buf[1] = (uint8_t)(val & 0xFF);
}

void USART1_SendTelemetry(int16_t vx_mm_s, int16_t vth_mrad_s, const MPU6050_RawData_t *imu)
{
    uint8_t frame[FB_FRAME_LEN];
    uint8_t sum = 0;

    frame[0] = FB_HEAD_0;
    frame[1] = FB_HEAD_1;
    put_i16_be(&frame[2], vx_mm_s);
    put_i16_be(&frame[4], vth_mrad_s);

    if (imu != 0) {
        put_i16_be(&frame[6],  imu->ax);
        put_i16_be(&frame[8],  imu->ay);
        put_i16_be(&frame[10], imu->az);
        put_i16_be(&frame[12], imu->gx);
        put_i16_be(&frame[14], imu->gy);
        put_i16_be(&frame[16], imu->gz);
    } else {
        for (uint8_t i = 6; i < 18; i++) {
            frame[i] = 0;
        }
    }

    for (uint8_t i = 2; i < 18; i++) {
        sum = (uint8_t)(sum + frame[i]);
    }
    frame[18] = sum;
    frame[19] = FB_TAIL;

    for (uint8_t i = 0; i < FB_FRAME_LEN; i++) {
        USART1_SendByte(frame[i]);
    }
}

void USART1_IRQHandler(void)
{
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET ||
        USART_GetFlagStatus(USART1, USART_FLAG_FE)  != RESET ||
        USART_GetFlagStatus(USART1, USART_FLAG_NE)  != RESET) {
        (void)USART_ReceiveData(USART1);
        rx_idx = 0;
        return;
    }

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t byte = (uint8_t)USART_ReceiveData(USART1);

        if (rx_idx == 0) {
            if (byte == CMD_HEAD_0) {
                rx_buf[rx_idx++] = byte;
            }
        } else if (rx_idx == 1) {
            if (byte == CMD_HEAD_1) {
                rx_buf[rx_idx++] = byte;
            } else {
                rx_idx = (byte == CMD_HEAD_0) ? 1 : 0;
            }
        } else {
            rx_buf[rx_idx++] = byte;
            if (rx_idx >= CMD_FRAME_LEN) {
                uint8_t sum = (uint8_t)((rx_buf[2] + rx_buf[3] + rx_buf[4] + rx_buf[5]) & 0xFF);
                if (rx_buf[7] == CMD_TAIL && rx_buf[6] == sum) {
                    g_robot_cmd.vx_mm_s    = (int16_t)(((uint16_t)rx_buf[2] << 8) | rx_buf[3]);
                    g_robot_cmd.vth_mrad_s = (int16_t)(((uint16_t)rx_buf[4] << 8) | rx_buf[5]);
                    g_robot_cmd.updated    = 1;
                }
                rx_idx = 0;
            }
        }
    }
}
