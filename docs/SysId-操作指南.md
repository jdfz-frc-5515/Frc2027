# SysId 操作指南（CTRE Phoenix6 底盘）

本文只针对本工程的实际配置：CTRE Phoenix6 swerve 底盘、`SignalLogger` 的 `.hoot` 日志、Tuner X 转换、`TunerConstants.java` 的增益结构。

相关代码位置：

- 三个 SysId 例程：`src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java`
- 手柄绑定：`src/main/java/frc/robot/RobotContainer.java`（`configureSysIdBindings()`）
- 增益常量：`src/main/java/frc/robot/generated/TunerConstants.java`
- 朝向 PID 参数：`src/main/java/frc/robot/Constants.java`（`AutoConstants.moveToPoseRotationkP/kI/kD`）
- PathPlanner 机器人参数：`src/main/deploy/pathplanner/settings.json`

## 0. 手柄怎么跑测试

按住左肩键（LB）作为安全键，再配合动作键，松开立即中断：

| 操作 | 动作 |
| --- | --- |
| LB + Y | 准静态 正向（quasistatic forward） |
| LB + A | 准静态 反向（quasistatic reverse） |
| LB + X | 动态 正向（dynamic forward） |
| LB + B | 动态 反向（dynamic reverse） |
| 按 RB | 循环切换被表征对象：平移 → 转向 → 旋转 |

当前选中的对象显示在 SmartDashboard 的 `SysId/Target`。测试必须在机器人 **enabled（teleop）** 状态下进行。

## 1. 结果从哪来：只有 hoot 日志，没有 wpilog

三个例程的 `SysIdRoutine.Config` 里只写状态、`Mechanism` 的日志回调传的是 `null`，数据全部由 `SignalLogger` 自动记录，所以：

- 数据在 SystemCore 的 `.hoot` 文件里。默认路径：优先「第一块 U 盘的 `logs/` 目录」，没有 U 盘时是 `/home/systemcore/logs/`。SystemCore 上自动日志默认开启，不需要手动 `SignalLogger.start()`。
- 三个例程各自写一个状态 entry：`SysIdTranslation_State` / `SysIdSteer_State` / `SysIdRotation_State`，SysId 靠它切分 quasi / dynamic 数据集。
- 一轮测试（4 次）做完立刻断电。SignalLogger 不会自己分段，两轮测试混进同一个 hoot 日志会导致 SysId 拒绝分析。

另一条路是把 `Mechanism` 第二个参数（`null`）换成真正的 `SysIdRoutineLog` 消费者，让数据进 `DataLogManager` 的 wpilog、再用 DataLogTool 拉取。但本工程没有启动 `DataLogManager`（`RobotBase` 不会自动启动），需要额外加一行，因此不作为默认方案。

## 2. 取出并转换

1. 拔 U 盘，把 `.hoot` 拷到电脑。
2. 用 Tuner X 的 Hoot 日志转换（Log Extractor）把 `.hoot` 转成 `.wpilog`。转换前可以先在 Tuner X 里看曲线做粗判：`MotorVoltage` 是否单调爬升、`Velocity` 是否线性、有没有被限流削平。曲线本身有问题的话后面的拟合没有意义。
3. SysId → `Open data file` 选这个 `.wpilog`。

## 3. 怎么分析

SysId 里先在 `state` 下拉中选对应的 entry（`SysIdTranslation_State` 等），否则无法自动识别 quasi / dynamic 段。机制类型统一用 **Simple Motor**；Gain Settings Preset 选 **Talon FX**，Controller Type 选设备端——因为本工程 `kSteerClosedLoopOutput` 和 `kDriveClosedLoopOutput` 都是 `Voltage`，不要选 SPARK / 电流输出预设。

| 手柄测试 | voltage | position | velocity | 产出 |
| --- | --- | --- | --- | --- |
| 平移（LB+Y/A/X/B） | 任一驱动电机 `MotorVoltage`（ID 1/3/5/7） | 同台电机 `Position` | 同台电机 `Velocity` | kS / kV / kA（**转子 rps**） |
| 转向（同上） | 转向电机 `MotorVoltage`（ID 2/4/6/8） | 同台 `Position` | 同台 `Velocity` | kS/kV/kA + LQR 给出的 kP/kD（**方位角**） |
| 旋转（同上） | `Rotational_Rate`（例程里自己写的 entry） | `Pigeon2_Yaw` × π/180 | `Pigeon2_AngularVelocityZWorld` × π/180 | 角速度响应特性，可选算 MOI |

旋转这一行的字段映射来自 `SwerveRequest.SysIdSwerveRotation` 的 javadoc 原文。要求 ×π/180 是因为 Pigeon 报角度、SysId 按弧度拟合。

## 4. 单位换算

`SwerveModule` 创建驱动电机时把 `Feedback.RotorToSensorRatio` 和 `SensorToMechanismRatio` 都设成 1.0，而 `SwerveModuleConstants.DriveMotorGains` 的注释写明“operate on motor rotor rotations (before the gear ratio)”；转向电机设了 `RotorToSensorRatio = 18.75`，注释写明“operate on azimuth rotations (after the gear ratio)”。因此：

- 转向、旋转：直接用电机自己的 `Position` / `Velocity`，**不需要换算**，拟合值可直接填。
- 平移：直接用驱动电机信号时同样不需要换算；若按整车轮速 m/s 拟合，必须换算：

```text
每转子圈前进距离 = 2π × kWheelRadius / kDriveGearRatio
                = 2π × 0.0508 / 5.357142857 ≈ 0.0596 m / 转子圈

kV_rotor = kV_wheel × 0.0596
kA_rotor = kA_wheel × 0.0596
kS 不变
```

自检：稳态 12 V 对应 `kSpeedAt12Volts = 5.76 m/s`，正常应拟合出 `kV_wheel ≈ 2.08 V/(m/s)`、`kV_rotor ≈ 0.124 V/(rot/s)`、`kS ≈ 0.1~0.5 V`。差一个数量级就是单位选错。

## 5. 参数填到哪个文件哪个字段

| 来源 | 文件与字段 | 现值 |
| --- | --- | --- |
| 平移 kS/kV/kA（转子） | `TunerConstants.java` → `driveGains.withKS().withKV().withKA()` | kS=0, kV=0, 无 kA, kP=0.1 |
| 转向 kP/kD（方位角） | `TunerConstants.java` → `steerGains.withKP().withKD()`，保留 `withStaticFeedforwardSign(UseClosedLoopSign)` | kP=100, kD=0.5, kS/kV/kA=0 |
| 旋转 | 本工程没有用 `FieldCentricFacingAngle`，朝向控制是 WPILib 的 `m_rotationController`（`CommandSwerveDrivetrain`），比例参数在 `Constants.AutoConstants.moveToPoseRotationkP/kI/kD` | 5 / 2 / 0 |
| 最高速 | `TunerConstants.kSpeedAt12Volts` 与 `settings.json` 的 `maxDriveSpeed`，两处同时改 | 5.76 / 5.76 |
| MOI / 质量（可选） | `settings.json` 的 `robotMass`、`robotMOI`（`RobotConfig.fromGUISettings()` 读取） | 48 / 6.7546 |

几个容易踩的点：

- `kSpeedAt12Volts` 在**闭环**驱动下不参与力矩计算，`SwerveModuleConstants.SpeedAt12Volts` 的注释原文是“If using closed loop control, this value is ignored”。本工程请求都是 `DriveRequestType.Velocity`，所以驱动前馈只能靠 `driveGains.kV/kA`，调 `kSpeedAt12Volts` 不会改善跟踪。
- 转向请求是默认的 `SteerRequestType.Position`（无速度规划），`kV/kA` 没有目标速度可乘，效果只体现在 `kP/kD` 上；`kS/kV` 保持 0 即可。
- `TunerConstants.java` 是 Tuner X Swerve Project Generator 生成的（文件头有标注）。手改后不要再点一次生成，否则会被覆盖；要么把改动同步回生成器输入，要么把这份文件纳入评审保护。
- 旋转那条还有官方用途：把 voltage 换成某一台驱动电机的 `MotorVoltage` 再分析一次，可以反推整车 MOI，填到 `settings.json` 的 `robotMOI`。

## 6. 跑之前必须先处理的一个配置坑

`TunerConstants.java` 里 `driveInitialConfigs` 给**驱动电机**设了 `SupplyCurrentLimit = 30 A`（注释写的是“Swerve azimuth 不需要大扭矩”，显然是从转向配置复制过来的）。库随后只改 stator / 峰值扭矩电流（`kSlipCurrent = 120 A`），不会覆盖这条供电限流。

4 V 阶跃的动态测试在中高速段会吃掉几十安供电，30 A 会提前削顶，导致拟合出的 kV/kA 偏小、残差异常。正式跑之前把它改到 60~70 A，或至少清楚数据为什么被压平。

## 7. 改完怎么验证

```powershell
.\gradlew.bat build --offline "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

部署后手动推一段，看低速是否还抖；再用 SysId 的预测曲线对比实测，或直接反算 `12 / kV_wheel` 是否接近 `kSpeedAt12Volts` 与实车极速。

注意 `Constants.AutoConstants.followPathTranslationkP` 那一组是 PathPlanner 的路径跟踪 PID，和 SysId 结果是两套东西，不要混填。
