#ifndef DM_GRAVITY_H
#define DM_GRAVITY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 支持的最大自由度 */
#define GRAVITY_MAX_DOF 8u

/**
 * @file  gravity.h
 * @brief 重力补偿（在线正运动学方案）
 *
 * 原理：对每个关节 j，把"它之后所有连杆"的重力对它的力矩累加，
 *       再投影到该关节的转轴上：
 *
 *          τg[j] = Σ  ( (c_i − p_j) × (m_i · g) ) · ẑ_j
 *                  i≥j
 *
 *          c_i  : 连杆 i 质心的世界坐标（正运动学算出）
 *          p_j  : 关节 j 的世界坐标
 *          ẑ_j  : 关节 j 转轴的世界方向
 *          g    : 重力向量（默认 0,0,-9.81）
 *
 * 输出的是"电机需要输出的力矩"，用来抵消重力。
 *
 * 本模块只做数学运算，不依赖 motor / joint，保持 dsp 层纯粹。
 */

/* ============================================================
 *  模型数据
 * ============================================================ */

/**
 * 一个连杆的惯性参数（重力补偿只需要质量和质心）。
 *
 * ⚠ 如果连杆上装了电机/减速器，**必须把它们的质量按合并质心算进来**：
 *      m = m_link + m_motor
 *      c = (m_link*c_link + m_motor*c_motor) / m
 *   否则 J1/J2 会严重欠补偿（往下掉）。
 */
typedef struct {
    float mass;   /**< 质量 kg */
    float com[3]; /**< 质心，在本连杆坐标系下，单位 m */
} gravity_link_t;

/**
 * 一个关节的几何参数（来自 URDF 的 <joint>）。
 *
 * 变换关系：T_link = T_parent · Trans(origin) · RPY(rpy) · Rot(axis, q)
 */
typedef struct {
    float origin[3]; /**< 相对父连杆的平移，m */
    float rpy[3];    /**< 相对父连杆的姿态（URDF 的 rpy，弧度） */
    float axis[3];   /**< 转轴方向（关节坐标系，单位向量） */
} gravity_joint_t;

/**
 * 整个机械臂的模型。
 *
 * joint[i] 描述"第 i 个关节"，link[i] 描述"该关节驱动的连杆"，
 * 两者按链式顺序排列：joint[0].parent = 基座，joint[i].parent = link[i-1]。
 */
typedef struct {
    uint8_t dof;                    /**< 自由度数（≤ GRAVITY_MAX_DOF） */
    const char *name;               /**< 模型名，仅用于调试打印 */
    const gravity_joint_t *joint;   /**< 关节数组，长度 = dof */
    const gravity_link_t *link;     /**< 连杆数组，长度 = dof */
    float gravity[3];               /**< 世界系重力向量，竖直安装用 0,0,-9.81 */
    float scale;                    /**< 全局比例，标定用；为负可实现整体反向 */
} gravity_model_t;

/* ============================================================
 *  接口
 * ============================================================ */

/**
 * @brief 绑定模型（只保存指针，不复制数据）。
 * @param model 模型指针，必须是静态存储；传 NULL 表示解绑
 * @retval true = 绑定成功
 */
bool Gravity_Init(const gravity_model_t *model);

/**
 * @brief 计算所有关节的重力补偿力矩。1 kHz 调用。
 * @param q 各关节角度（弧度），长度 = dof
 * @retval true = 计算完成；false = 未初始化或 dof 越界
 * @note 角度必须与模型零位一致（先在机械零位调用 Joint_SetZero）。
 */
bool Gravity_Update(const float *q);

/** @brief 取全部结果（只读数组，长度 = dof）。 */
const float *Gravity_GetTau(void);

/** @brief 取单个关节的补偿力矩 N·m；越界返回 0。 */
float Gravity_GetTauJoint(uint8_t j);

/**
 * @brief 整体缩放系数（标定用）。
 * @param scale 1.0 = 按模型算；0.8 = 补 80%；-1.0 = 整体反向
 */
void Gravity_SetScale(float scale);


/** @brief 读取当前缩放系数。 */
float Gravity_GetScale(void);

/**
 * @brief 修改重力方向（基座不是竖直安装时用）。
 * @param x/y/z 世界系重力向量，例如倾斜 10° 时 z = -9.81*cos(10°)
 */
void Gravity_SetDirection(float x, float y, float z);

/**
 * @brief 轴非法的关节位图（bit i = 第 i 号关节的轴是 0 向量）。
 *
 * 非 0 说明 URDF 里该关节没填 axis（导出时没选 Reference Axis），
 * 该关节的重力补偿结果不可信，需要重新导出或手工补轴。
 */
uint8_t Gravity_GetBadAxisMask(void);

/** @brief 当前绑定的模型（可能为 NULL）。 */
const gravity_model_t *Gravity_GetModel(void);

/** @brief 默认模型（来自 URDF 的 7 轴控制器）。 */
const gravity_model_t *Gravity_GetDefaultModel(void);

#ifdef __cplusplus
}
#endif

#endif /* DM_GRAVITY_H */
