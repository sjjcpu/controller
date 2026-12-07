/**
 * @file  motor_task.c
 * @brief 1 kHz 电机任务：上电 → 初始化 → 敲门 → 置零 → 使能 → 维持通信 + 重力补偿
 *
 * 执行顺序：
 *   ① 开电源（P7 的 24V + 5V）
 *   ② 初始化 CAN1、逐台敲门确认在线
 *   ③ 关节表初始化，全部使能
 *   ④ 标定：失能 → 等停稳 → 记零位 → 重新使能
 *   ⑤ 每 1 ms：收反馈 → 发指令 → 算重力补偿 → 写回力矩
 *
 * 本任务只做"调用"，实现分散在：
 *   收发   Joint_Update()                 device/joint
 *   使能   Joint_EnableAll()              device/joint
 *   补偿   Gravity_Update()/GetTauJoint() dsp/gravity
 *   力矩   Joint_SetTorque()              device/joint
 */
#include "motor_task.h"

#include "LED.h"
#include "cmsis_os2.h"
#include "global_data.h"
#include "gravity.h"
#include "joint.h"
#include "main.h"
#include "motor.h"

/* ============================================================
 *  时序参数
 * ============================================================ */

/** 上电后等电机内部自检的时间（毫秒） */
#define MOTOR_TASK_POWER_UP_MS 200u

/** 状态灯亮度（0~255，太亮刺眼） */
#define MOTOR_TASK_LED_DIM 16u

/**
 * 上电自动置零（标定专用）。
 *
 * 1 = 使能后失能 → 等停稳 → 把当前姿态记成零点 → 重新使能
 * 0 = 不置零
 */
#define ZERO_ON_BOOT 1

/** 置零前等待电机完全停稳的时间（毫秒） */
#define ZERO_ON_BOOT_SETTLE_MS 300u

/**
 * 掉线自动重连的扫描周期（毫秒），0 = 关闭。
 *
 * 每到这个周期检查一次：只要有一台不在线，就单独对它
 * 清故障 + 重新使能（不影响其他电机，也不阻塞循环）。
 */
#define MOTOR_RECOVER_PERIOD_MS 0u

/* ============================================================
 *  重力补偿配置
 * ============================================================ */

/** 重力补偿总开关：0 = 关闭（电机完全自由），1 = 打开 */
#define GRAVITY_ENABLE 1

/**
 * 世界重力方向（URDF 的 base_link 坐标系）。
 * 默认竖直安装、Z 轴朝上 → (0, 0, -9.81)。
 */
#define GRAVITY_GX 0.0f
#define GRAVITY_GY 0.0f
#define GRAVITY_GZ (-9.81f)

/** 补偿强度系数：1.0 = 按模型全额，0.8 = 只补 80%，-1.0 = 整体反向 */
#define GRAVITY_SCALE 1.0f

/* 逐个关节开关：1 = 该关节发补偿，0 = 恒为 0 */
#define GRAVITY_EN_J1 0
#define GRAVITY_EN_J2 0
#define GRAVITY_EN_J3 0
#define GRAVITY_EN_J4 0
#define GRAVITY_EN_J5 1
#define GRAVITY_EN_J6 1
#define GRAVITY_EN_J7 1

/** 由上面 7 个开关拼成的位掩码（bit0 = J1） */
#define GRAVITY_MASK                                                                    \
    ((uint8_t)(((GRAVITY_EN_J1) != 0 ? 0x01u : 0x00u) | ((GRAVITY_EN_J2) != 0 ? 0x02u : 0x00u) | \
               ((GRAVITY_EN_J3) != 0 ? 0x04u : 0x00u) | ((GRAVITY_EN_J4) != 0 ? 0x08u : 0x00u) | \
               ((GRAVITY_EN_J5) != 0 ? 0x10u : 0x00u) | ((GRAVITY_EN_J6) != 0 ? 0x20u : 0x00u) | \
               ((GRAVITY_EN_J7) != 0 ? 0x40u : 0x00u)))

/** 每关节补偿力度系数（在 GRAVITY_SCALE 之上再乘一次） */
static const float K_GRAV_SCALE[7] = {
    1.0f, /* J1（重力沿轴，实际不需要）*/
    1.0f, /* J2 */
    1.1f, /* J3 */
    1.3f, /* J4 */
    1.2f, /* J5 */
    1.2f, /* J6 */
    1.0f, /* J7 */
};

#if (GRAVITY_ENABLE != 0)

/**
 * 关节角方向：q_urdf = sign · q_motor + offset
 *
 * +1 = 电机正方向与 URDF 轴一致，-1 = 相反。
 */
static const float K_CAL_SIGN[7] = {+1.0f, +1.0f, +1.0f, +1.0f, -1.0f, +1.0f, +1.0f};

/** 关节零点偏置（rad）：URDF 的 q=0 对应电机读数多少 */
static const float K_CAL_OFFSET[7] = {0.0f, 0.0f, 3.14159265f, -0.1f, 0.0f, 0.0f, 0.0f};

/**
 * 出力方向：tau = sign · tau_model
 *
 * 与 K_CAL_SIGN 的区别：那个改输入角度，这个直接翻输出力矩。
 */
static const float K_TAU_SIGN[7] = {
    +1.0f, /* J1 */
    -1.0f, /* J2 */
    -1.0f, /* J3 */
    -1.0f, /* J4 */
    -1.0f, /* J5 */
    -1.0f, /* J6 */
    +1.0f, /* J7 */
};

#endif /* GRAVITY_ENABLE */

/**
 * @brief 1 kHz 电机任务入口。
 * @param argument FreeRTOS 线程参数，本任务不使用
 */
void Motor_Task(void *argument)
{
    uint8_t enabled;

    (void)argument;

    /* ---------- 1) 上电：只用 P7（OUT1 + 5V） ---------- */
    Motor_PowerOn();
    osDelay(MOTOR_TASK_POWER_UP_MS);

    /* ---------- 2) 板载指示灯 ---------- */
    LED_init();

    /* ---------- 3) 初始化：按 K_CFG 启动 CAN1 ---------- */
    Motor_Init();

    /* ---------- 4) 敲门：逐台发零刚度帧，等应答 ---------- */
    Motor_Probe(HAL_GetTick());

    /* ---------- 5) 关节表初始化 + 全部使能 ---------- */
    Joint_Init(); /* kp=0：完全不出力，位置目标对齐实测位置 */
    enabled = Joint_EnableAll(HAL_GetTick());

    /* 状态灯：绿 = 全部在线，黄 = 部分在线，红 = 一台都没有 */
    if (enabled == 0u) {
        LED_set_color(MOTOR_TASK_LED_DIM, 0u, 0u);
    } else if (enabled < Joint_GetCount()) {
        LED_set_color(MOTOR_TASK_LED_DIM, MOTOR_TASK_LED_DIM, 0u);
    } else {
        LED_set_color(0u, MOTOR_TASK_LED_DIM, 0u);
    }

#if (ZERO_ON_BOOT != 0)
    /* ---------- 标定：把当前姿态记成零点 ---------- */
    Joint_DisableAll();
    osDelay(ZERO_ON_BOOT_SETTLE_MS);
    (void)Joint_SetZeroAll();
    osDelay(50u);
    (void)Joint_EnableAll(HAL_GetTick());
#endif

    g_global.system_running = 1u;

#if (GRAVITY_ENABLE != 0)
    /* ---------- 6) 重力补偿初始化 ---------- */
    (void)Gravity_Init(Gravity_GetDefaultModel());
    Gravity_SetDirection(GRAVITY_GX, GRAVITY_GY, GRAVITY_GZ);
    Gravity_SetScale(GRAVITY_SCALE);

    /* URDF 里关节没填轴（axis = 0,0,0）时补偿不可信，用紫灯提示 */
    if (Gravity_GetBadAxisMask() != 0u) {
        LED_set_color(MOTOR_TASK_LED_DIM, 0u, MOTOR_TASK_LED_DIM);
    }
#endif

    /* ---------- 7) 主循环 ---------- */
    for (;;) {
        const uint32_t now = HAL_GetTick();

        /* ① 收全部反馈，再把上一轮的指令按各自周期发出去 */
        Joint_Update(now);

#if (GRAVITY_ENABLE != 0)
        {
            const uint8_t cnt = Joint_GetCount();
            float q[GRAVITY_MAX_DOF];

            /* ② 采角度：电机读数 → URDF 角度（符号 + 零点偏置） */
            for (uint8_t j = 0u; j < cnt; j++) {
                q[j] = (K_CAL_SIGN[j] * Joint_GetPos(j)) + K_CAL_OFFSET[j];
            }

            /* ③ 正运动学 + 逐关节累加重力力矩 */
            (void)Gravity_Update(q);

            /* ④ 写回：掩码 + 系数 + 方向（未使能的电机由电机层自行丢弃） */
            for (uint8_t j = 0u; j < cnt; j++) {
                const float tau_j = ((GRAVITY_MASK & (uint8_t)(1u << j)) != 0u)
                                        ? (Gravity_GetTauJoint(j) * K_GRAV_SCALE[j] * K_TAU_SIGN[j])
                                        : 0.0f;
                Joint_SetTorque(j, tau_j);
            }
        }
#endif

#if (MOTOR_RECOVER_PERIOD_MS != 0u)
        /* ⑤ 掉线自动重连：只处理掉线的那几台 */
        {
            static uint32_t s_next_recover_ms = 0u;

            if ((int32_t)(now - s_next_recover_ms) >= 0) {
                s_next_recover_ms = now + MOTOR_RECOVER_PERIOD_MS;

                for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
                    if (!Joint_IsOnline(j)) {
                        (void)Joint_Recover(j, now);
                    }
                }
            }
        }
#endif

        g_global.online_count = Joint_OnlineCount();
        g_global.loop_tick++;

        osDelay(1u);
    }
}
