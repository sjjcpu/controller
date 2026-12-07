# custom_controller —— 7 轴主臂自定义控制器

RoboMaster 自定义控制器（主臂）固件。基于 STM32H723VGT6，通过 CAN 驱动 7 台达妙（DAMIAO）
BLDC 关节电机，带**静态重力补偿**，并把关节角以 200 Hz 通过串口发给从臂做位置跟随。

---

## 一、硬件平台

| 项 | 配置 |
|---|---|
| MCU | STM32H723VGT6（LQFP100） |
| 主频 | 275 MHz |
| RTOS | FreeRTOS（CMSIS-RTOS v2，tick = 1 kHz） |
| 电机驱动器 | 达妙 DM-MC-Board02 |
| 电机 | J1/J2 = DM4310，J3~J7 = DM3507 |
| 总线 | CAN1，1 Mbps，经典帧 |
| 调试口 | UART1（PA9/PA10，115200） |

### 电机配置（`device/motor/motor.c` 的 `K_CFG[]`）

| 关节 | CAN ID | 主 ID | PMAX | VMAX | TMAX | 发送周期 |
|---|---|---|---|---|---|---|
| J1 | 1 | 0x11 | 12.500 | 30 | 10 | 2 ms（500 Hz） |
| J2 | 2 | 0x12 | 12.500 | 30 | 10 | 2 ms（500 Hz） |
| J3 | 3 | 0x13 | 12.566 | 50 | 5 | 4 ms（250 Hz） |
| J4 | 4 | 0x14 | 12.566 | 50 | 5 | 4 ms（250 Hz） |
| J5 | 5 | 0x15 | 12.566 | 50 | 5 | 4 ms（250 Hz） |
| J6 | 6 | 0x16 | 12.566 | 50 | 5 | 4 ms（250 Hz） |
| J7 | 7 | 0x17 | 12.566 | 50 | 5 | 4 ms（250 Hz） |

> ⚠️ `PMAX / VMAX / TMAX` **必须与驱动器里的实际设置一致**。达妙 MIT 协议是 12 bit 定点编码，
> 量程不对会让位置/速度/力矩按比例缩放。

---

## 二、目录结构与分层

```
custom_controller/
├── application/          全局数据（关节枚举、系统状态）
├── bsp/                  板级支持：只管寄存器，不含业务
│   ├── can/              FDCAN 收发
│   ├── uart/             UART1 + DMA 发送
│   └── LED/              WS2812 状态灯
├── device/               设备层：把外设封装成"电机/关节/链路"
│   ├── motor/            达妙电机 MIT 协议、探测、使能、恢复
│   ├── joint/            关节抽象（目标/反馈/增益/零点）
│   ├── telemetry/        串口遥测格式化
│   └── master_link/      发给从臂的二进制位置帧
├── dsp/                  纯算法，不碰硬件
│   └── gravity/          正运动学 + 重力力矩（URDF 模型）
├── task/                 任务层：**只调用，不实现**
│   ├── motor_task/       1 kHz 电机任务（主流程）
│   └── print_task/       200 Hz 位置帧发送
├── Core/                 CubeMX 生成的 HAL 初始化
├── Drivers/              ST HAL 库
├── Middlewares/          FreeRTOS
└── tools/                烧录脚本
```

**分层规则**：`task → device → bsp`，`dsp` 是纯算法，`application` 只放共享数据。
任务层不允许写实现，只能调用下面几层。

---

## 三、上电流程

`task/motor_task/motor_task.c` 的 `Motor_Task()`：

```
① Motor_PowerOn()        打开 P7 的 24V + 5V
② LED_init()             状态灯
③ Motor_Init()           按 K_CFG 启动 CAN1
④ Motor_Probe()          逐台发零刚度帧，确认谁在线（最多等 1 s）
⑤ Joint_Init()           关节表初始化（kp=0，目标对齐实测位置）
   Joint_EnableAll()     全部使能
   ✅ 绿 = 全部在线 / 黄 = 部分在线 / 红 = 一台都没有
⑥ 【置零】Disable → 等 300 ms → SetZeroAll → Enable
⑦ Gravity_Init()         绑定 URDF 模型，设置重力方向和强度
⑧ 进入 1 kHz 主循环
```

**第 ⑥ 步是标定用的**：上电那一刻的姿态被记成新的零点。要关闭就把
`ZERO_ON_BOOT` 改成 0。

---

## 四、1 kHz 主循环

```c
for (;;) {
    Joint_Update(now);        /* 收全部反馈 → 按周期把上一轮指令发出去 */

    /* 重力补偿 */
    q[j] = K_CAL_SIGN[j] * Joint_GetPos(j) + K_CAL_OFFSET[j];   /* 电机角 → URDF 角 */
    Gravity_Update(q);                                          /* 算补偿力矩 */
    Joint_SetTorque(j, tau[j] * K_GRAV_SCALE[j] * K_TAU_SIGN[j]); /* 写回 */

    osDelay(1);
}
```

`Joint_Update()` 内部顺序：

```
Motor_Poll()       清空 CAN 接收 FIFO
Joint_PushCmd()    把关节的 target/vel/kp/kd/tor 交给电机层
Motor_Update()     状态检查 + 按各自周期发送（2 ms / 4 ms）
Joint_SyncFeedback()  把电机反馈回填到关节结构体
```

---

## 五、重力补偿原理

`dsp/gravity/gravity.c` 的 `Gravity_Update()`，纯静力学：

### 1. 正运动学（4×4 齐次变换）

```
T = I
for i in 0..6:
    T = T · Trans(origin_i)        /* 移到关节位置 */
    T = T · RPY(rpy_i)             /* 转到关节坐标系 */
    轴_i = R(T) · axis_i            /* 轴换到世界系 */
    T = T · Rot(axis_i, q_i)       /* 绕轴转 q_i */
    质心_i = T · com_i              /* 连杆质心世界坐标 */
```

### 2. 力矩累加

对每个关节 j，把 j 及其后所有连杆的重力力矩投影到转轴上：

```
τ_j = − Σ_{i≥j} ( (c_i − p_j) × m_i·g ) · ẑ_j
```

负号表示"电机要出的力"与重力方向相反。

### 3. 模型数据

- `K_JOINT[]`：7 个关节的 origin / rpy / axis（来自 SolidWorks 导出的 URDF）
- `K_LINK[]`：7 段连杆的质量与质心（含电机等装配件，由 SolidWorks 质量属性导出）
- 重力方向：`GRAVITY_GX/GY/GZ`，默认 `(0, 0, −9.81)`

### 4. 不做的事

不含惯性力、科氏力、摩擦、外部负载补偿。**只适合慢速/准静态场合。**

---

## 六、调参入口一览

### `task/motor_task/motor_task.c`

| 宏 / 表 | 作用 |
|---|---|
| `ZERO_ON_BOOT` | 1 = 上电自动置零 |
| `MOTOR_RECOVER_PERIOD_MS` | 掉线自动重连周期，0 = 关闭 |
| `GRAVITY_ENABLE` | 补偿总开关 |
| `GRAVITY_GX/GY/GZ` | 世界重力方向 |
| `GRAVITY_SCALE` | 补偿强度（1.0 = 全额） |
| `GRAVITY_EN_J1..J7` | 逐关节开关 |
| `K_GRAV_SCALE[7]` | 逐关节力度系数 |
| `K_CAL_SIGN[7]` | 关节角方向（输入） |
| `K_CAL_OFFSET[7]` | 关节零点偏置（输入） |
| `K_TAU_SIGN[7]` | 补偿出力方向（输出） |

### 其他

| 文件 | 内容 |
|---|---|
| `device/motor/motor.c` | `K_CFG[]`：CAN ID / PMAX / VMAX / TMAX / 周期 |
| `device/motor/motor.h` | `MOTOR_FAULT_DETECT_ENABLE`：掉线判定开关 |
| `device/joint/joint.h` | `JOINT_DEFAULT_KD`：默认阻尼 |

### 三个符号表的区别（容易混）

```
K_CAL_SIGN   改"输入角度"：q = sign × pos      → 电机转向与模型相反时用
K_CAL_OFFSET 改"输入零点"：q = pos + offset    → 零位差一个角度时用
K_TAU_SIGN   改"输出力矩"：tau = sign × tau    → 补偿顶的方向反了时用
```

> 注意：`K_CAL_SIGN` 翻转的是角度，而重力力矩随角度大致是余弦关系（偶函数），
> **在零位附近改它几乎不影响力矩方向**。要翻力矩请用 `K_TAU_SIGN`。

---

## 七、串口输出

### `task/print_task/print_task.c` —— 发给从臂的位置帧

200 Hz，21 字节：

```
0xA5 0x5A | 版本 | 关节数 | 序号 | q0..q6 (int16 × 0.001 rad) | CRC16
```

**用串口助手直接看是乱码，这是正常的**（二进制帧）。

### 调试用文本遥测

`device/telemetry` 提供 `Telemetry_SendJoint()` / `Telemetry_SendJointCsv()`，
可以按需把关节信息格式化后发出去，便于用串口助手查看。

---

## 八、编译与烧录

### 编译

```powershell
cmake --build D:\STM32_Project\custom_controller\cmake-build-debug
```

或直接用 CLion 的 Build。

### 烧录（无线 CMSIS-DAP）

```bat
tools\flash_stlink.bat
```

脚本会先清理残留的 openocd 进程再烧录——**残留进程占着 3333/4444/6666 端口是最常见的烧录失败原因**。

手动命令：

```powershell
openocd -f daplink\dap-h7.cfg ^
        -c "adapter speed 250" ^
        -c "program cmake-build-debug/custom_controller.elf verify reset exit"
```

> 无线 DAP 偶发 `CMSIS-DAP command CMD_INFO failed`，**拔插一次 USB** 即可恢复。

---

## 九、已知问题 / 待办

| 问题 | 状态 |
|---|---|
| J7 收不到反馈（`rx_count = 0`），无法使能 | 待查驱动器 CAN ID / 主 ID |
| J6 模型力矩恒为 0 | 待查腕部几何（质心是否落在轴线上） |
| J4 相位偏差（< 90° 过补偿、> 90° 不足） | 用 `K_CAL_OFFSET[3]` 微调 |
| 力矩偶发延迟跳变 | 建议 CubeMX 里打开 `Auto Retransmission`、加大 TX FIFO |
| link2 质量 0.072 kg 偏小 | 待确认（SolidWorks 里是"用户覆盖"值） |

---

## 十、相关工程

| 仓库 / 目录 | 说明 |
|---|---|
| [sjjcpu/robotic_arm](https://github.com/sjjcpu/robotic_arm) | 从臂（7 轴 + 末端执行器，串口接收位置帧做位置跟随） |

主从同步的帧格式在 `device/master_link/master_link.h`，从臂侧对应 `device/slave_link/`。
