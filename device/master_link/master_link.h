#ifndef DM_MASTER_LINK_H
#define DM_MASTER_LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file  master_link.h
 * @brief 主臂 → 从臂 的位置同步帧发送（UART1 + DMA）
 *
 * 帧格式（小端，共 21 字节）：
 *
 *   偏移  长度  内容
 *   0     2    帧头 0xA5 0x5A
 *   2     1    协议版本（当前 0x01）
 *   3     1    关节数（当前 7）
 *   4     1    序号（0..255 回绕，可用于丢帧统计）
 *   5     14   q0..q6，每关节 int16，单位 0.001 rad
 *   19    2    CRC16-CCITT（覆盖偏移 2..18）
 *
 * 发送周期 5 ms（200 Hz），占用约 4.2 kB/s。
 */

/** 帧头 */
#define MASTER_LINK_HEAD0 0xA5u
#define MASTER_LINK_HEAD1 0x5Au
/** 协议版本 */
#define MASTER_LINK_VERSION 0x01u
/** 位置量化：1 LSB = 0.001 rad */
#define MASTER_LINK_POS_SCALE 1000.0f
/** 一帧长度 */
#define MASTER_LINK_FRAME_LEN 21u

/**
 * @brief 初始化（启动串口发送通道）。
 * @note 底层 UART 已由 CubeMX 初始化，这里只是记录状态。
 */
void MasterLink_Init(void);

/**
 * @brief 把当前关节角打包成帧发出去。
 *
 * @param q   关节角数组（rad，URDF 定义）
 * @param n   个数，最多 7
 * @retval true  已交给 DMA
 * @retval false 参数非法或上一帧还没发完
 */
bool MasterLink_Send(const float *q, uint8_t n);

/** @brief 累计成功发出的帧数。 */
uint32_t MasterLink_GetTxCount(void);

/** @brief 累计因为 DMA 忙而丢掉的帧数。 */
uint32_t MasterLink_GetDropCount(void);

#ifdef __cplusplus
}
#endif

#endif /* DM_MASTER_LINK_H */
