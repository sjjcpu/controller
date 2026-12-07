/**
 * @file  gravity.c
 * @brief 重力补偿：4×4 齐次变换正运动学 + 逐关节重力力矩累加
 *
 * 计算流程：
 *   ① 用 4×4 齐次变换矩阵沿关节链递推，得到每个关节的位置、转轴方向、
 *      以及每段连杆的质心世界坐标
 *   ② 对每个关节 j，把 j 之后所有连杆的重力对它的力矩投影到转轴上累加
 *   ③ 取反得到电机需要输出的补偿力矩
 *
 * 只做静态重力补偿：不含惯性、科氏、摩擦。
 */
#include "gravity.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "joint.h"

/**
 * @brief 绕轴转 q 的旋转矩阵（直接把 q 和轴分量代入）。
 *
 *     R = I + sin(q)·[a]× + (1-cos(q))·[a]×²
 *
 * 展开后就是下面 9 个式子；转轴内部会归一化。
 *
 * @param R    输出 3×3
 * @param axis 转轴方向（不必是单位向量）
 * @param q    关节角（弧度）
 */
static void rot_axis_matrix(float R[3][3], const float axis[3], float q)
{
    const float c = cosf(q);
    const float s = sinf(q);
    const float t = 1.0f - c;
    float n;
    float x, y, z;

    /* 转轴归一化 */
    n = sqrtf((axis[0] * axis[0]) + (axis[1] * axis[1]) + (axis[2] * axis[2]));
    if (n < 1e-9f) {
        x = 0.0f;
        y = 0.0f;
        z = 1.0f;
    } else {
        x = axis[0] / n;
        y = axis[1] / n;
        z = axis[2] / n;
    }

    R[0][0] = (t * x * x) + c;
    R[0][1] = (t * x * y) - (s * z);
    R[0][2] = (t * x * z) + (s * y);

    R[1][0] = (t * x * y) + (s * z);
    R[1][1] = (t * y * y) + c;
    R[1][2] = (t * y * z) - (s * x);

    R[2][0] = (t * x * z) - (s * y);
    R[2][1] = (t * y * z) + (s * x);
    R[2][2] = (t * z * z) + c;
}


/* ============================================================
 *  4×4 齐次变换矩阵工具
 *
 *  T = [ R  p ]
 *      [ 0  1 ]
 *
 * 平移和旋转合并成一个矩阵，递推就是矩阵连乘：
 *   T_link = T_parent · Trans(origin) · RPY(rpy) · Rot(axis, q)
 * ============================================================ */

/** @brief 4×4 单位阵。 */
static void mat4_identity(float T[4][4])
{
    for (uint8_t r = 0u; r < 4u; r++) {
        for (uint8_t c = 0u; c < 4u; c++) {
            T[r][c] = (r == c) ? 1.0f : 0.0f;
        }
    }
}

/** @brief 4×4 矩阵乘：out = A·B（允许 out 与 A/B 相同）。 */
static void mat4_mul(float out[4][4], const float A[4][4], const float B[4][4])
{
    float tmp[4][4];

    for (uint8_t r = 0u; r < 4u; r++) {
        for (uint8_t c = 0u; c < 4u; c++) {
            tmp[r][c] = (A[r][0] * B[0][c]) + (A[r][1] * B[1][c]) +
                        (A[r][2] * B[2][c]) + (A[r][3] * B[3][c]);
        }
    }

    for (uint8_t r = 0u; r < 4u; r++) {
        for (uint8_t c = 0u; c < 4u; c++) {
            out[r][c] = tmp[r][c];
        }
    }
}

/** @brief 由平移量构造 4×4。 */
static void mat4_from_trans(float T[4][4], const float p[3])
{
    mat4_identity(T);
    T[0][3] = p[0];
    T[1][3] = p[1];
    T[2][3] = p[2];
}

/** @brief 由 3×3 旋转矩阵构造 4×4（平移为 0）。 */
static void mat4_from_rot(float T[4][4], const float R[3][3])
{
    mat4_identity(T);
    for (uint8_t r = 0u; r < 3u; r++) {
        for (uint8_t c = 0u; c < 3u; c++) {
            T[r][c] = R[r][c];
        }
    }
}

/** @brief 点变换：out = T·[p;1]（含平移）。 */
static void mat4_point(float out[3], const float T[4][4], const float p[3])
{
    out[0] = (T[0][0] * p[0]) + (T[0][1] * p[1]) + (T[0][2] * p[2]) + T[0][3];
    out[1] = (T[1][0] * p[0]) + (T[1][1] * p[1]) + (T[1][2] * p[2]) + T[1][3];
    out[2] = (T[2][0] * p[0]) + (T[2][1] * p[1]) + (T[2][2] * p[2]) + T[2][3];
}

/** @brief 方向变换：out = R·v（不含平移）。 */
static void mat4_dir(float out[3], const float T[4][4], const float v[3])
{
    out[0] = (T[0][0] * v[0]) + (T[0][1] * v[1]) + (T[0][2] * v[2]);
    out[1] = (T[1][0] * v[0]) + (T[1][1] * v[1]) + (T[1][2] * v[2]);
    out[2] = (T[2][0] * v[0]) + (T[2][1] * v[1]) + (T[2][2] * v[2]);
}

/**
 * @brief 由 URDF 的 rpy 生成旋转矩阵：R = Rz(yaw)·Ry(pitch)·Rx(roll)
 * @param R 输出
 * @param rpy 弧度
 */
static void rot_from_rpy(float R[3][3], const float rpy[3])
{
    const float cr = cosf(rpy[0]);
    const float sr = sinf(rpy[0]);
    const float cp = cosf(rpy[1]);
    const float sp = sinf(rpy[1]);
    const float cy = cosf(rpy[2]);
    const float sy = sinf(rpy[2]);

    R[0][0] = (cy * cp);
    R[0][1] = ((cy * sp * sr) - (sy * cr));
    R[0][2] = ((cy * sp * cr) + (sy * sr));

    R[1][0] = (sy * cp);
    R[1][1] = ((sy * sp * sr) + (cy * cr));
    R[1][2] = ((sy * sp * cr) - (cy * sr));

    R[2][0] = -sp;
    R[2][1] = (cp * sr);
    R[2][2] = (cp * cr);
}

/* ============================================================
 *  对外接口
 * ============================================================ */

/* ============================================================
 *  模型数据（URDF 12-02 导出）
 * ============================================================ */

/** 关节几何（axis 由旧版世界轴反推 —— 本次导出未填轴） */
/** 关节几何（URDF 2026-12-03 导出，所有轴都是局部 Z 方向） */
static const gravity_joint_t K_JOINT[] = {
    /*  origin(x, y, z)              rpy(roll, pitch, yaw)          axis(x, y, z)   */
    {{0.0f, 0.0f, 0.0f},            {0.0f, 0.0f, -1.5708f},        {0.0f, 0.0f, 1.0f}},       /* joint1 */
    {{0.0f, -0.00042818f, 0.04f},   {1.5708f, -1.5708f, 0.0f},    {0.0f, 0.0f, -1.0f}},       /* joint2 */
    {{0.0f, 0.097f, 0.0f},          {1.5708f, 0.0f, 0.0f},        {0.0f, 0.0f, -1.0f}},       /* joint3 */
    {{0.0f, 0.0f, -0.0739f},        {1.5708f, -1.5708f, 0.0f},    {0.0f, 0.0f, -1.0f}},        /* joint4 */
    {{0.124f, 0.0027065f, 0.0f},    {0.0f, 1.5708f, 0.0f},        {0.0f, 0.0f, -1.0f}},       /* joint5 */
    {{0.0f, 0.041f, 0.0975f},       {-1.5708f, 0.0f, -3.1416f},   {0.0f, 0.0f, -1.0f}},       /* joint6 */
    {{0.0f, -0.0295f, 0.041f},      {1.5708f, 0.0f, -3.1416f},    {0.0f, 0.0f, -1.0f}},       /* joint7 */
};

/** 连杆质量与质心（URDF 2026-12-03 导出） */
static const gravity_link_t K_LINK[] = {
    /*   mass(kg)                com(x, y, z) 在本连杆坐标系0.0769190f */
    {0.379000f, {-0.000035f, -0.005506f, 0.038074f}},        /* link1 (SW 修正) */
    {0.072000f, {-0.004025f, 0.053509f, 0.002271f}},        /* link2 (SW 修正) */
    {0.362000f, {-0.000002f, 0.006678f, -0.037567f}},        /* link3 (SW 修正) */
    {0.233000f, {0.098954f, 0.006310f, 0.001235f}},        /* link4 (SW 修正) */
    {0.212000f, {0.000000f, 0.037502f, 0.083193f}},        /* link5 (SW 修正) */
    {0.186000f, {0.000000f, -0.027593f, 0.038472f}},        /* link6 (SW 修正) */
    {0.040000f, {0.000000f, 0.022147f, 0.017497f}},        /* link7 (SW 修正) */
};

/** 默认模型：竖直安装，重力沿 −Z */
static const gravity_model_t K_MODEL_DEFAULT = {
    .dof = (uint8_t)(sizeof(K_JOINT) / sizeof(K_JOINT[0])),
    .name = "controller-7dof",
    .joint = K_JOINT,
    .link = K_LINK,
    .gravity = {0.0f, 0.0f, -9.81f},
    .scale = 1.0f,
};

/* ============================================================
 *  运行时状态
 * ============================================================ */

/** 当前绑定的模型 */
static const gravity_model_t *s_model = &K_MODEL_DEFAULT;

/** 运行时重力向量（可被 SetDirection 覆盖） */
static float s_g[3] = {0.0f, 0.0f, -9.81f};

/** 运行时比例系数 */
static float s_scale = 1.0f;

/** 各关节补偿力矩 */
static float s_tau[GRAVITY_MAX_DOF];

/** 轴非法的关节位图（bit i = J(i+1) 的轴是 0 向量） */
static uint8_t s_axis_bad = 0u;

/** 是否算过至少一次 */
static bool s_ready = false;
/**
 * @brief 绑定模型。
 */
bool Gravity_Init(const gravity_model_t *model)
{
    if (model == NULL) {
        s_model = NULL;
        s_ready = false;
        return false;
    }

    if ((model->dof == 0u) || (model->dof > GRAVITY_MAX_DOF) ||
        (model->joint == NULL) || (model->link == NULL)) {
        return false;
    }

    s_model = model;
    s_g[0] = model->gravity[0];
    s_g[1] = model->gravity[1];
    s_g[2] = model->gravity[2];
    s_scale = model->scale;

    for (uint8_t i = 0u; i < GRAVITY_MAX_DOF; i++) {
        s_tau[i] = 0.0f;
    }

    s_ready = false;

    return true;
}

/**
 * @brief 计算各关节重力补偿力矩。
 */
bool Gravity_Update(const float *q)
{
    /* 4×4 齐次变换矩阵：链上当前的 T，以及一个临时矩阵 */
    static float T[4][4];
    static float T_tmp[4][4];
    /* 关节位置（世界系） */
    static float p_joint[GRAVITY_MAX_DOF][3];
    /* 连杆质心（世界系） */
    static float p_com[GRAVITY_MAX_DOF][3];
    /* 关节轴（世界系） */
    static float ax_world[GRAVITY_MAX_DOF][3];

    const gravity_model_t *m = s_model;
    if ((m == NULL) || (q == NULL)) {
        return false;
    }

    if ((m->dof == 0u) || (m->dof > GRAVITY_MAX_DOF)) {
        return false;
    }

    /* ---- 1) 正运动学：用 4×4 齐次变换矩阵递推 ---- */
    /* 基座：T = I */
    mat4_identity(T);

    for (uint8_t i = 0u; i < m->dof; i++) {
        float R_org[3][3];
        float R_axis[3][3];

        /* ① T = T · Trans(origin)：先移到本关节的位置 */
        mat4_from_trans(T_tmp, m->joint[i].origin);
        mat4_mul(T, T, T_tmp);

        /* 关节位置 = T 的平移列 */
        p_joint[i][0] = T[0][3];
        p_joint[i][1] = T[1][3];
        p_joint[i][2] = T[2][3];

        /* ② T = T · RPY(rpy)：换成关节坐标系的朝向 */
        rot_from_rpy(R_org, m->joint[i].rpy);
        mat4_from_rot(T_tmp, R_org);
        mat4_mul(T, T, T_tmp);

        /* ③ 此时 T 的旋转部分 = R_joint，用它把轴换到世界系 */
        mat4_dir(ax_world[i], T, m->joint[i].axis);

        /* 保护：轴为 0 向量说明 URDF 没填（导出时没选 Reference Axis）。
           这种关节的正运动学无意义，直接按 0 力矩处理，避免算出 NaN。 */
        if ((fabsf(ax_world[i][0]) + fabsf(ax_world[i][1]) + fabsf(ax_world[i][2])) < 1e-6f) {
            s_axis_bad |= (uint8_t)(1u << i);
            ax_world[i][0] = 0.0f;
            ax_world[i][1] = 0.0f;
            ax_world[i][2] = 0.0f;
        } else {
            s_axis_bad &= (uint8_t)~(1u << i);
        }

        /* ④ T = T · Rot(axis, q)：绕本关节的轴转 q */
        rot_axis_matrix(R_axis, m->joint[i].axis, q[i]);
        mat4_from_rot(T_tmp, R_axis);
        mat4_mul(T, T, T_tmp);

        /* ⑤ 质心：c = T · com */
        mat4_point(p_com[i], T, m->link[i].com);
    }
    /* ---- 2) 逐关节累加重力力矩 ---- */
    for (uint8_t j = 0u; j < m->dof; j++) {
        float tau = 0.0f;

        for (uint8_t i = j; i < m->dof; i++) {
            /* 力臂：质心 − 关节位置 */
            const float rx = p_com[i][0] - p_joint[j][0];
            const float ry = p_com[i][1] - p_joint[j][1];
            const float rz = p_com[i][2] - p_joint[j][2];

            /* 重力：F = m·g */
            const float fx = m->link[i].mass * s_g[0];
            const float fy = m->link[i].mass * s_g[1];
            const float fz = m->link[i].mass * s_g[2];

            /* 力矩：t = r × F */
            const float tx = (ry * fz) - (rz * fy);
            const float ty = (rz * fx) - (rx * fz);
            const float tz = (rx * fy) - (ry * fx);

            /* 投影到关节轴 */
            tau += (tx * ax_world[j][0]) + (ty * ax_world[j][1]) + (tz * ax_world[j][2]);
        }

        /* 电机输出 = 反向 */
        s_tau[j] = -s_scale * tau;
    }

    for (uint8_t i = m->dof; i < GRAVITY_MAX_DOF; i++) {
        s_tau[i] = 0.0f;
    }

    s_ready = true;

    return true;
}

/**
 * @brief 取全部补偿力矩。
 */
const float *Gravity_GetTau(void)
{
    return s_tau;
}

/**
 * @brief 取单个关节的补偿力矩。
 */
float Gravity_GetTauJoint(uint8_t j)
{
    if ((j >= GRAVITY_MAX_DOF) || !s_ready) {
        return 0.0f;
    }

    return s_tau[j];
}

/**
 * @brief 设置整体缩放系数（标定用）。
 */
void Gravity_SetScale(float scale)
{
    s_scale = scale;
}

/**
 * @brief 读取缩放系数。
 */
float Gravity_GetScale(void)
{
    return s_scale;
}

/**
 * @brief 修改重力方向。
 */
void Gravity_SetDirection(float x, float y, float z)
{
    s_g[0] = x;
    s_g[1] = y;
    s_g[2] = z;
}

/**
 * @brief 轴非法的关节位图（bit i = 第 i 号关节的轴是 0 向量）。
 */
uint8_t Gravity_GetBadAxisMask(void)
{
    return s_axis_bad;
}
/**
 * @brief 当前模型。
 */
const gravity_model_t *Gravity_GetModel(void)
{
    return s_model;
}

/**
 * @brief 默认模型。
 */
const gravity_model_t *Gravity_GetDefaultModel(void)
{
    return &K_MODEL_DEFAULT;
}


#ifdef __cplusplus
}
#endif
