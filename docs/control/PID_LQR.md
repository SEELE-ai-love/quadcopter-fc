# PID / LQR Control Design · 双控制方法

本文记录板端串级 PID 与 LQR 状态反馈控制。工程通过 `FLIGHT_CONTROL_MODE` 选择控制方式，现有 PID 与 LQR 共用姿态目标、状态输入和电机混控接口。LQR 分支包含姿态与高度状态反馈。

## 1. Cascaded PID / 板端串级控制

当前数据链为：

```mermaid
flowchart TB
    REF["Attitude Target / 目标姿态"] --> ANG["Angle Loop / 角度外环"]
    ANG --> RATE["Rate Target / 目标角速度"]
    RATE --> INNER["Rate Loop / 角速度内环"]
    GYRO["Gyro Feedback / 角速度反馈"] --> INNER
    INNER --> MIX["Mixer / 混控修正"]
```

位置PD输出附加倾角；高度速度内环输出公共油门修正。角度和角速度反馈仍沿用现有工程的轴定义。PID限幅、积分阈值与微分低通见 [pid.c](../../F405_BSP/pid.c)，控制集成见 [Control_task.c](../../F405_BSP/Control_task.c)。

## 2. LQR / 悬停附近的状态反馈设计

LQR 控制律参考老师 F570 HAL 工程中的姿态状态反馈实现。状态和输入可写为：

```text
x = [alpha_x, alpha_y, alpha_z, omega_x, omega_y, omega_z]^T
u = [tau_x, tau_y, tau_z]^T

x_dot = A x + B u

A = [ 0_(3×3)  I_(3×3) ]
    [ 0_(3×3)  0_(3×3) ]

B = [ 0_(3×3) ]
    [ J_body^-1 ]

J_body = diag(Jx, Jy, Jz)
```

`alpha`是模型中的小角度姿态量，`omega`为对应角速度，`tau`为力矩。模型轴不能直接套用常见飞控的Roll/Pitch命名，应与本工程实测方向建立映射；大角度运动不满足这里的简化关系。

通过状态代价Q与输入代价R平衡姿态误差、角速度和控制力矩：

```text
cost = integral( x_error^T Q x_error + u^T R u ) dt
u = -K x_error
x_error = x - x_reference
```

老师工程中的姿态反馈增益已放入板端控制分支，Yaw 角差在反馈前归一化。该接口保留与现有电机混控的连接。

```mermaid
flowchart TB
    MODEL["Hover Model / 悬停线性模型"] --> QR["Q / R Weights / 状态与控制权重"]
    QR --> K["Riccati Solution / 反馈增益 K"]
    X["State Error / 状态误差 x - x_ref"] --> LAW["State Feedback / 状态反馈 u = -K e"]
    K --> LAW
    LAW --> SAT["Torque Limits / 力矩约束"]
    SAT --> PLANT["Model Response / 模型响应分析"]
```

## 3. Interface Boundary / 两种输出不能直接替换

| 项目 | 串级 PID | LQR |
| --- | --- | --- |
| 输入 | 姿态角、角速度、目标值 | 姿态角误差、角速度、目标值 |
| 输出 | 现有工程定义的混控修正量 | 姿态反馈修正量 |
| 参数 | PID增益、积分与输出限幅 | 状态反馈增益 |
| 与电机的关系 | 进入现有 Mixer | 进入同一现有 Mixer |

LQR 与 PID 通过 `FLIGHT_CONTROL_MODE` 切换，两个分支分别计算姿态修正量，再进入现有电机混控。

## 4. AK09916 / 磁力计

ICM-20948 内部 AK09916 通过 I2C bypass 接入。初始化检查磁力计 WHO_AM_I 并设置连续测量模式；更新函数读取 ST1、磁场 XYZ 和 ST2，数据有效时换算为微特斯拉，存入 `IMU_DATA_T.magn`。

官方接口参考：[MathWorks — lqr](https://www.mathworks.com/help/control/ref/lti.lqr.html)。
