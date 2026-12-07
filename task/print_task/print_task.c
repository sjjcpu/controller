/**
 * @file  print_task.c
 * @brief 主臂任务：把 7 个关节角打包成位置同步帧，200 Hz 发给从臂
 *
 * 输出走 UART1 + DMA（PA9），帧格式见 device/master_link/master_link.h：
 *
 *   0xA5 0x5A | 版本 | 关节数 | 序号 | 7×int16(×0.001rad) | CRC16   = 21 字节
 *
 * 带宽：21 B × 200 Hz = 4.2 kB/s（115200 的 37%）。
 *
 * @note 用串口助手直接看会显示成"乱码"——那是二进制帧，正常现象。
 *       想同时看可读数字，把 TEXT_TELEMETRY_EVERY_N 从 0 改成 100
 *       （每 0.5 秒插一行文本，格式：J1位置,J1力矩,J2位置,J2力矩,...）。
 */
#include "print_task.h"

#include "cmsis_os2.h"
#include "global_data.h"
#include "joint.h"
#include "main.h"
#include "master_link.h"
#include "telemetry.h"

/** 发送周期：5 ms = 200 Hz */
#define MASTER_LINK_PERIOD_MS 5u

/**
 * 每隔多少帧插一条文本遥测（0 = 不发）。
 *
 * 200 Hz / 100 = 2 Hz。开启后串口里会夹杂可读文本，
 * 但从臂的解析器会忽略这些字节，不影响跟随。
 */
#define TEXT_TELEMETRY_EVERY_N 0u

/**
 * @brief 主臂任务入口。
 * @param argument FreeRTOS 线程参数，本任务不使用
 */
void Print_Task(void *argument)
{
    float q[7];
    uint32_t frame_no = 0u;

    (void)argument;

    MasterLink_Init();

    for (;;) {
        /* 采当前 7 个关节角 */
        for (uint8_t j = 0u; j < 7u; j++) {
            q[j] = Joint_GetPos(j);
        }

        (void)MasterLink_Send(q, 7u);

#if (TEXT_TELEMETRY_EVERY_N != 0u)
        frame_no++;
        if ((frame_no % TEXT_TELEMETRY_EVERY_N) == 0u) {
            (void)Telemetry_SendJointCsv(7u,
                                         (uint32_t)(JOINT_INFO_POS | JOINT_INFO_TOR),
                                         JOINT_J1, JOINT_J2, JOINT_J3, JOINT_J4,
                                         JOINT_J5, JOINT_J6, JOINT_J7);
        }
#else
        (void)frame_no;
#endif

        osDelay(MASTER_LINK_PERIOD_MS);
    }
}
