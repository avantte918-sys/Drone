# RFLEX 模式修改清单

2026-12-04 · WSL Ubuntu · APM 源码基线 `81924b5` · AI 辅助实现和验证。

RFLEX 已在本分支的 ArduCopter 多旋翼模式表中注册，完整名为 `RFLEX`，四字符显示名为 `RFLX`，MAVLink `custom_mode=31`。分支的 MAVLink 方言把 29 分配给 RATE_ACRO，源码为 offboard 预留了 30。碰撞门控成功切换时，DataFlash 的 `MODE.Rsn=56` 对应新增的 `RFLEX_IMPACT`。

## 当前控制权

| 环境 | 当前行为 |
|---|---|
| ArduCopter SITL 多旋翼，启用 GUIDED 和模拟 INS | 可在一次显式开启的任务窗口内检测碰撞并进入 RFLEX。切入时运行现有 LAND 初始化，随后每轮执行 LAND 控制器，心跳仍报告 31。这样每轮都有姿态、油门指令和落地处理。 |
| 实机多旋翼，启用 GUIDED 和 RFLEX | 模式已注册，`init()` 拒绝进入。SITL 采样、任务窗口命令和模式参数仅在仿真构建中启用。 |
| 机库 | 本阶段可观察模式和事件。模型推理、观测和动作报文、控制权握手、超时处置均留待下一阶段定义。 |

`AVAILABLE_MODES` 将 RFLEX 报为不可手选。直接发送 `SET_MODE`、`MAV_CMD_DO_SET_MODE`，或把 31 配到模式开关，均不能绕过碰撞门控。RFLEX 自身禁止解锁。切回 LAND 或其他合法模式沿用 Copter 的标准入口。

## 从开窗到切换

1. 飞控处于 GUIDED、已解锁并确认在空中，已通过起飞阶段，飞控高度估计和主 IMU 健康。
2. 在预期碰撞前，由飞控配置接受的地面站系统 ID 发送 `MAV_CMD_USER_2`（31011），`param1=1` 开窗，其他参数置零。已有模式 20 使用的 `MAV_CMD_USER_1` 保持原有用途。开窗前会检查高度与下降余量。
3. 窗口最长 **10 秒飞控时间**。窗口打开时重复发 1 只确认当前状态。碰撞、超时、人工干预或退出 GUIDED 会消耗窗口。开始下一次任务时先发 0 关闭并复位，再发 1。开窗失败可根据原因纠正后重试。开窗、取消和复位不写入 EEPROM。
4. 任一有效碰撞分支命中即消费该窗口，再用撞击前的高度与下降速度复核。通过后，主循环调用标准 `set_mode()`。RFLEX 的 `init()` 还会复查一次飞行状态。成功后由标准飞控链路发出心跳并写入 `MODE` 记录。余量不足时也会锁存这次判定，之后的反弹无法补触发。

| 判据 | 当前实现 |
|---|---|
| 强冲击 | 主加速度计两个不同时间戳的校正后、低通前比力样本，模长均 ≥ 8 g，间隔 ≤ 5 ms。 |
| 组合冲击 | 比力模长 ≥ 3 g，且 ≤ 50 ms 时间窗内的机体系角速度向量变化量 ≥ 3 rad/s。角速度取主陀螺仪的前端滤波输出，按飞控主循环比较三轴向量差。 |
| 削顶 | 记录从开窗起主加速度计削顶计数的增量，单凭削顶不触发。 |
| 高度余量 | 从首次候选冲击前选取不超过 120 ms 的可信快照。要求 `AGL − max(向下速度, 0) × 0.20 s ≥ RFLEX_MIN_AGL`。高度快照约每 15 ms 更新，候选冲击期间冻结。 |
| 拒绝或取消 | 未解锁、已落地或疑似落地、仍在起飞、离开 GUIDED、飞控已有 failsafe、围栏越界、电机急停或联锁断开、主 IMU 更换或不健康、采样队列溢出或超时。遥控模式开关操作以及有效遥控横滚、俯仰、偏航杆越出死区都会撤销窗口。 |

`RFLEX_MIN_AGL` 的默认值为 **0.25 m**，允许范围为 0.1–10 m。0.20 s 是预留下降时间。两者均为本阶段的仿真初值。8 g、3 g 和 3 rad/s 沿用先前任务日志提出的候选阈值，误检率、漏检率及实机适用性尚待多架次日志验证。

下视测距已配置时，使用健康、无当前跳变且最近有读数的测距高度。采集快照时要求倾角约小于等于 45°。没有配置下视测距时，默认要求 AHRS 有效离地高度。对于当前地面与起飞点等高的 XH1 平面场景，可设置 `RFLEX_FLAT_HOME=1`，显式使用 EKF 相对 home 高度近似 AGL。默认值为 0。已配置的测距失效后仅在撞击前的有效快照仍满足时效时允许使用它。

## 机库侧如何区分窗口、判定和模式

| 观测 | 含义 |
|---|---|
| 31011 的 `COMMAND_ACK=ACCEPTED` 和 `RFLEX window open` | 本次窗口已开。 |
| `RFLEX impact strong` 或 `RFLEX impact combined` | 飞控已检测到候选冲击，并记录比力、角速度变化与削顶增量。 |
| DataFlash `RFLX` | 每个已判定的窗口一条。含决定时刻、冲击起始时刻、分支、比力（g）、角速度变化（rad/s）、削顶增量、撞击前高度快照的时刻、高度（m）、下向速度（m/s）、余量结果 `MOK` 和实际切入结果 `Entered`。强分支的 `DR=0` 表示该分支未使用角速度差。 |
| 飞控发出的 `HEARTBEAT.custom_mode=31` | 机库在线确认 RFLEX 已生效的依据。回看日志时核对 `MODE.ModeNum=31`、`MODE.Rsn=56`。 |

## 源码改动

| 文件 | 改动 |
|---|---|
| [mode_rflex.cpp](ArduCopter/mode_rflex.cpp) | 窗口命令、主 IMU 采集、两个碰撞分支、撞击前余量校验、事件记录和 SITL 的 LAND 委托。 |
| [mode.h](ArduCopter/mode.h)、[Copter.h](ArduCopter/Copter.h)、[mode.cpp](ArduCopter/mode.cpp) | 编号、类、实例、模式查询、拒绝外部直切，以及离开 GUIDED 时撤销窗口。 |
| [Copter.cpp](ArduCopter/Copter.cpp)、[system.cpp](ArduCopter/system.cpp) | 在模拟 INS 启动前安装观察函数；在原落地与坠机检查之后消费样本并决定是否切换。 |
| [GCS_MAVLink_Copter.cpp](ArduCopter/GCS_MAVLink_Copter.cpp)、[ModeReason.h](libraries/AP_Vehicle/ModeReason.h) | 模式发现、31011 命令分发和专用切换原因。 |
| [Parameters.h](ArduCopter/Parameters.h)、[Parameters.cpp](ArduCopter/Parameters.cpp) | 新增 `RFLEX_` 参数组，使用 G2 扩展表中空闲的索引 21。 |
| [config.h](ArduCopter/config.h)、[build_options.py](Tools/scripts/build_options.py) | 多旋翼模式注册开关和 SITL 专用门控的构建条件。 |
| [AP_InertialSensor_SITL.h](libraries/AP_InertialSensor/AP_InertialSensor_SITL.h)、[AP_InertialSensor_SITL.cpp](libraries/AP_InertialSensor/AP_InertialSensor_SITL.cpp) | 对模拟 IMU 暴露校正后的逐样本比力与采样时间戳。 |
| [AP_InertialSensor.h](libraries/AP_InertialSensor/AP_InertialSensor.h)、[AP_InertialSensor_config.h](libraries/AP_InertialSensor/AP_InertialSensor_config.h) | 将现有模拟 INS 开关的默认定义移入配置头，供独立编译单元一致判断。 |
| [rflex_sitl.py](Tools/autotest/rflex_sitl.py) | 启动本地 SITL，检查协议发现、模式心跳、负例和实际写入的 DataFlash 日志。 |

## 已验证的结果

| 场景 | 观测 |
|---|---|
| SITL 强冲击注入 | 约 10.25 g，`RFLX.Entered=1`，心跳 31，日志模式切换原因 56。 |
| SITL 组合冲击注入 | 约 3.71 g、角速度差 3.04 rad/s，心跳 31，切换原因 56。单独中等比力、超出配对时间窗的角速度变化均未切入。 |
| 高度余量拒绝 | 开窗后将最小高度调至 9 m，在约 3.02 m 高度检测到 10.25 g 冲击。`MOK=0`、`Entered=0`，没有模式 31 记录。 |
| 窗口生命周期 | 未解锁、已解锁未离地、起飞初期、空中直接要求 31、LAND 模式均被拒绝。窗口超时、横滚杆人工干预、离开 GUIDED 均撤销窗口，同一窗口内的重试未产生第二次切换。 |
| GCS 失联保护 | 在任务窗口内停止 GCS 心跳，SITL 按既有 failsafe 设置切入 LAND。DataFlash 记录 `MODE.ModeNum=9`、`Rsn=5`，没有 RFLEX 判定或进入记录。 |
| XH1 MuJoCo 场景 | 临时 WSL 测试驱动复用现有模型、推进、JSON 桥和接近上位机，使用 MuJoCo 3.16.0 并设置 `RFLEX_FLAT_HOME=1`。31011 开窗被接受。仿真 49.752 s 出现首次装甲板接触，接触力 12.305 N。继续运行至 50.752 s，期间未观测到 RFLEX，最终心跳仍为 GUIDED（4）。该次场景未验证机库接管或碰撞恢复。 |

SITL 从 `81924b5` 的独立源码副本叠加本次修改后编译，使用本机此前准备的固定版本依赖。通过校验的可执行文件已放入原工程的 `build/sitl/bin/arducopter`，SHA-256 为 `89f05c3baa713ecd8ccce5f43a200b916e9de4cad451f73e009ac1dc4e8ea1ba`。

MicoAir405v2 已通过 Waf 板级配置。该工作区缺少 ChibiOS 子模块，补取固定提交的依赖包两次超时，板级编译在 ChibiOS 的 `fatfs.mk` 依赖处中止。此次交付的是已验证的 SITL 可执行文件，板级固件和真机飞行尚未验证。

### 在本机 WSL 复验

以下命令复用本机已安装的 pymavlink 2.4.50。WSL 环境已有 pymavlink 时可省略 `PYTHONPATH` 设置。

```bash
cd /home/user/src/Drone
source /home/user/venvs/xh1-sitl/bin/activate
export PYTHONPATH=/mnt/d/Miniconda/Miniconda_install/envs/mujoco/Lib/site-packages
for scenario in strong combined margin cancel failsafe; do
    python -B Tools/autotest/rflex_sitl.py --binary build/sitl/bin/arducopter --case "$scenario" || break
done
```

在 Windows 的 `drone_xh1` 根目录可用下列命令选择本次二进制。

```powershell
& 'D:\Miniconda\Miniconda_install\envs\mujoco\python.exe' -B -m prelaunch.run_sitl --sitl-binary /home/user/src/Drone/build/sitl/bin/arducopter
```

这个现有入口会在首次接触时返回，上位机也会在发现非 GUIDED 时重新请求 GUIDED。它适合检查撞前链路。上表中的接触后观察另用了临时测试驱动。下一阶段对接机库时，应在飞控确认 RFLEX 后停止原上位机的 GUIDED 请求。模式注册和门控本身没有引入模型文件、训练命令或新的控制报文。
