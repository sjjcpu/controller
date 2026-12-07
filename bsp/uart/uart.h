#ifndef DM_UART_H
#define DM_UART_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 阻塞发送超时（毫秒）：超过说明对端没接或流控异常，避免死等 */
#define UART_TIMEOUT_MS 20u

/** DMA 发送缓冲大小（一帧最长的字节数） */
#define UART_DMA_BUF_SIZE 512u

/* ---- 阻塞发送（短数据、初始化阶段用） ---- */

bool uart_send(const uint8_t *data, uint16_t len);
bool uart_send_str(const char *text);

/* ---- DMA 发送（周期数据用，不占用调用者时间） ---- */

/**
 * @brief 用 DMA 发送一段数据。
 * @param data 数据指针（函数内部会拷贝，调用返回后即可复用）
 * @param len  1..UART_DMA_BUF_SIZE
 * @retval true  已启动传输
 * @retval false 参数非法、长度超限，或上一帧还没发完
 *
 * 发送完成后由 HAL_UART_TxCpltCallback 清忙标志，期间调用返回 false，
 * 调用方可以直接丢弃这一帧（遥测场景丢一帧无所谓）。
 */
bool uart_send_dma(const uint8_t *data, uint16_t len);

/** @brief DMA 通道是否还在发送上一帧。 */
bool uart_dma_busy(void);

/** @brief 累计完成的 DMA 发送帧数，用于确认 DMA 真的在工作。 */
uint32_t uart_dma_tx_count(void);

#ifdef __cplusplus
}
#endif


#endif /* DM_UART_H */
