/**
 * @file  master_link.c
 * @brief 主臂 → 从臂 的位置同步帧发送实现
 *
 * 只做打包 + 交给 bsp/uart 的 DMA 发送，不直接碰寄存器。
 */
#include "master_link.h"

#include <stddef.h>

#include "uart.h"

/** 本模块最多发送几个关节 */
#define MASTER_LINK_MAX_JOINTS 7u

static uint32_t s_tx_count = 0u;
static uint32_t s_drop_count = 0u;
static uint8_t s_seq = 0u;

/**
 * @brief CRC16-CCITT（多项式 0x1021，初值 0xFFFF）。
 * @param data 数据
 * @param len  长度
 * @retval 16 位校验值
 */
static uint16_t MasterLink_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;

    for (uint16_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (uint8_t b = 0u; b < 8u; b++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/**
 * @brief 把浮点角度按 0.001 rad 量化成 int16，带饱和。
 */
static int16_t MasterLink_Quant(float rad)
{
    float v = rad * MASTER_LINK_POS_SCALE;

    if (v > 32767.0f) {
        v = 32767.0f;
    } else if (v < -32768.0f) {
        v = -32768.0f;
    }

    return (int16_t)v;
}

void MasterLink_Init(void)
{
    s_tx_count = 0u;
    s_drop_count = 0u;
    s_seq = 0u;
}

bool MasterLink_Send(const float *q, uint8_t n)
{
    uint8_t buf[MASTER_LINK_FRAME_LEN];
    uint16_t crc;
    uint16_t k = 0u;

    if ((q == NULL) || (n == 0u) || (n > MASTER_LINK_MAX_JOINTS)) {
        return false;
    }

    buf[0] = MASTER_LINK_HEAD0;
    buf[1] = MASTER_LINK_HEAD1;
    buf[2] = MASTER_LINK_VERSION;
    buf[3] = n;
    buf[4] = s_seq++;

    /* 7 个关节固定占 14 字节：不够的补 0 */
    for (uint8_t j = 0u; j < MASTER_LINK_MAX_JOINTS; j++) {
        const int16_t raw = (j < n) ? MasterLink_Quant(q[j]) : (int16_t)0;
        buf[5u + k] = (uint8_t)((uint16_t)raw & 0xFFu);
        k++;
        buf[5u + k] = (uint8_t)(((uint16_t)raw >> 8) & 0xFFu);
        k++;
    }

    crc = MasterLink_Crc16(&buf[2], (uint16_t)(MASTER_LINK_FRAME_LEN - 4u));
    buf[19] = (uint8_t)(crc & 0xFFu);
    buf[20] = (uint8_t)((crc >> 8) & 0xFFu);

    if (!uart_send_dma(buf, (uint16_t)MASTER_LINK_FRAME_LEN)) {
        s_drop_count++;
        return false;
    }

    s_tx_count++;

    return true;
}

uint32_t MasterLink_GetTxCount(void)
{
    return s_tx_count;
}

uint32_t MasterLink_GetDropCount(void)
{
    return s_drop_count;
}
