# Drone 工程相较于官方 ArduPilot 源码的改动

## 比对基线和范围

本说明以官方 ArduPilot/Copter 基线 `fb773567896014da007bca58358704d4a0d8516f`（工程文档标注为 ArduCopter 4.7.2）作为参照，对当前工程 `main` 的源码内容做文件级比对。

与官方基线比对后，实际改过的核心源码/板级配置文件只有以下 6 个；最新提交 `81924b5` 又在其中的两个文件上加入了 PWM7 云台功能。

| 文件 | 相对官方基线的变化 | 所属功能 |
|---|---:|---|
| `ArduCopter/mode_guided_nogps.cpp` | `+128 / -11` | 模式 20 高度起飞状态机 |
| `ArduCopter/mode.h` | `+17 / -1` | 模式 20 的接口和私有状态 |
| `ArduCopter/Copter.h` | `+1` | `ModeGuidedNoGPS` 访问 `Copter` 内部状态 |
| `ArduCopter/GCS_MAVLink_Copter.cpp` | `+23` | 自定义 MAVLink 命令和模式 20 消息隔离 |
| `ArduCopter/system.cpp` | `+6` | 启动时设置 Servo Mount 初始目标 |
| `libraries/AP_HAL_ChibiOS/hwdef/MicoAir405v2/hwdef.dat` | `+10` | MicoAir405v2 编译期启用云台功能 |

此外还新增了板级功能选择文件、测试脚本和说明文档。它们不属于飞控运行时算法本身。

## 按照启动和运行链路定位改动

下面沿用项目中的执行顺序：

```text
Bootloader
 └─► main()                          // AP_HAL_MAIN_CALLBACKS(&copter)
       └─► hal.run(argc, argv, &copter)
             └─► HAL_ChibiOS::run()
                   ├─ usb_initialise()
                   ├─ g_callbacks = &copter
                   └─ main_loop()
                         ├─ 底层初始化
                         ├─ g_callbacks->setup()
                         └─ g_callbacks->loop()
                               └─ AP::scheduler().loop()
```

### 0. Bootloader 和 `main()`

没有改动 Bootloader，也没有改动 `AP_HAL_MAIN_CALLBACKS`、`main()` 或 `hal.run()` 的入口代码。

`ArduCopter/Copter.cpp` 中的：

```cpp
AP_HAL_MAIN_CALLBACKS(&copter);
```

仍然是原来的启动入口。当前改动不会改变 Bootloader 跳转、USB 初始化或 HAL 主循环结构。

### 1. 编译期板级配置：在运行时启动链路之前生效

这部分不是某个运行时函数，而是生成固件时决定“哪些代码被编译进来”的阶段。

#### `MicoAir405v2/hwdef.dat`

文件末尾新增：

```text
include custom-590adad7.inc

undef HAL_MOUNT_ENABLED
define HAL_MOUNT_ENABLED 1
undef HAL_MOUNT_SERVO_ENABLED
define HAL_MOUNT_SERVO_ENABLED 1
define MICOAIR405V2_CAMERA_LEVEL_ON_BOOT 1
```

位置：`libraries/AP_HAL_ChibiOS/hwdef/MicoAir405v2/hwdef.dat:155-163`。

作用：

- 包含 MicoAir405v2 的官方自定义功能矩阵。
- 覆盖该矩阵原本的 `HAL_MOUNT_ENABLED=0`。
- 覆盖原本的 `HAL_MOUNT_SERVO_ENABLED=0`。
- 定义仅对 MicoAir405v2 生效的 `MICOAIR405V2_CAMERA_LEVEL_ON_BOOT`。

注意：PWM7/PWM8 的引脚映射本来就在原始 `hwdef.dat` 中，仍然是：

```text
PB8 TIM4_CH3 TIM4 PWM(7)
PB9 TIM4_CH4 TIM4 PWM(8)
```

最新改动没有重新映射 PWM7，也没有修改四旋翼电机输出。

#### `custom-590adad7.inc`

位置：`libraries/AP_HAL_ChibiOS/hwdef/MicoAir405v2/custom-590adad7.inc:1-820`。

这是编译期功能裁剪文件，共有 410 个 `undef`、122 个启用项和 288 个禁用项。与当前功能直接相关的宏包括：

- `MODE_GUIDED_NOGPS_ENABLED=1`
- `AP_RANGEFINDER_ENABLED=1`
- 光流相关功能
- `AP_CAMERA_ENABLED=1`
- `AP_CAMERA_SERVO_ENABLED=1`
- 多种 RC、OSD、罗盘、RPM 和 MAVLink 功能

该文件中原本的 `HAL_MOUNT_ENABLED=0`、`HAL_MOUNT_SERVO_ENABLED=0` 会被后面的 `hwdef.dat` 覆盖为 1，因此最终 MicoAir405v2 固件包含 Servo Mount 代码。

### 2. `g_callbacks->setup()`：飞控初始化阶段

`g_callbacks->setup()` 最终进入 `AP_Vehicle::setup()`，随后调用：

```cpp
Copter::init_ardupilot()
```

#### `ArduCopter/system.cpp`

位置：`ArduCopter/system.cpp:111-120`。

原有流程是：

```cpp
#if HAL_MOUNT_ENABLED
    camera_mount.init();
#endif
```

新增逻辑是：

```cpp
#if HAL_MOUNT_SERVO_ENABLED && defined(MICOAIR405V2_CAMERA_LEVEL_ON_BOOT) && MICOAIR405V2_CAMERA_LEVEL_ON_BOOT
    if (camera_mount.get_mount_type() == AP_Mount::Type::Servo) {
        camera_mount.set_angle_target(0.0f, 0.0f, 0.0f, false);
    }
#endif
```

它位于启动初始化阶段，发生在 `camera_mount.init()` 之后，`camera.init()` 之前。

作用：

- 如果当前板型启用了 Servo Mount，并且主云台类型是 Servo；
- 启动时把云台目标设置为滚转 0°、俯仰 0°、机体坐标系偏航 0°；
- 后续的姿态补偿仍由未修改的 `AP_Mount_Servo` 完成。

这段代码本身不直接写 PWM·7，也不读取舵机位置反馈。实际使用还需要运行参数，例如：

```text
MNT1_TYPE=1
SERVO7_FUNCTION=7
MNT1_DEFLT_MODE=2
```

### 3. `g_callbacks->loop()` → `AP::scheduler().loop()`：周期任务阶段

`AP_Vehicle::loop()` 调用调度器；Copter 的快速任务表中有：

```text
update_flight_mode()       // ArduCopter/Copter.cpp:136
camera_mount.update_fast() // ArduCopter/Copter.cpp:143-145
```

因此云台功能的完整链路是：

```text
setup()
 └─► Copter::init_ardupilot()
       └─► camera_mount.init()
             └─► set_angle_target(0, 0, 0, body-yaw)

loop()
 └─► scheduler.loop()
       ├─► AP_Mount::update_fast()
       │     └─► AP_Mount_Servo 的姿态补偿和 PWM 输出
       └─► Copter::update_flight_mode()
             └─► 当前飞行模式的 run()
```

#### `ArduCopter/mode_guided_nogps.cpp`

位置：`ArduCopter/mode_guided_nogps.cpp:7-140`。

这是改动最大的运行时文件。官方模式 20 原本只是调用：

```cpp
ModeGuided::angle_control_start();
ModeGuided::angle_control_run();
```

当前版本把它替换为固定高度起飞状态机：

1. `init()`：只允许在地面重新进入模式，初始化垂直位置控制器。
2. `start_height_takeoff()`：接收目标上升距离，检查解锁状态、测距健康、姿态倾角、量程和着地状态。
3. `run()`：由 `update_flight_mode()` 周期调用，控制电机解锁后的缓慢起飞和高度保持。
4. 目标高度达到误差和速度阈值并稳定 1 秒后，发送到达提示。
5. 测距失效、EKF 高度重置、20 秒超时或异常着地时，切换到 LAND。

当前实现的重要固定条件：

- 目标高度：`0.2-2.0 m`
- 最大上升速度：约 `0.5 m/s`
- 最大下降速度：约 `0.3 m/s`
- 垂直加速度：约 `0.5 m/s²`
- 起飞前最大滚转/俯仰：15°
- 到达判定：高度误差小于 `0.10 m`、垂直速度小于 `0.15 m/s`，持续 1 秒
- 未到达超时：20 秒

该模式只控制垂直高度和姿态，不保持水平位置。

#### `ArduCopter/mode.h`

位置：`ArduCopter/mode.h:1265-1302`。

增加了模式 20 的接口和状态变量：

- `start_height_takeoff(float height_m)`
- `exit()`
- `is_taking_off()`
- 禁止 `pause()` / `resume()`
- `_active`、`_reached`、`_airborne`
- `_height_m`、`_target_alt_m`
- `_attitude`
- `_reset_ms`、`_started_ms`、`_settled_ms`

它本身不执行逻辑，只是为调度循环中的 `ModeGuidedNoGPS::run()` 提供状态和接口。

#### `ArduCopter/Copter.h`

位置：`ArduCopter/Copter.h:217`。

增加：

```cpp
friend class ModeGuidedNoGPS;
```

这样模式 20 可以访问 `Copter` 内部的测距、EKF、着地状态、位置控制器和模式切换接口。这是编译期类声明改动，运行时作用体现在模式 20 的 `run()` 中。

#### `ArduCopter/GCS_MAVLink_Copter.cpp`

位置一：`ArduCopter/GCS_MAVLink_Copter.cpp:501-511`。

在 GCS 的 MAVLink 接收任务中增加：

```cpp
case MAV_CMD_USER_1:
    if (copter.flightmode->mode_number() != Mode::Number::GUIDED_NOGPS) {
        return MAV_RESULT_DENIED;
    }
    return copter.mode_guided_nogps.start_height_takeoff(packet.param1);
```

`MAV_CMD_USER_1` 的数值是 31010，`param1` 表示上升距离。这个命令是项目本地约定，不是通用 ArduPilot 起飞命令。

位置二：以下三个 MAVLink 目标消息处理函数的开头增加模式 20 特判：

- `handle_message_set_attitude_target()`：约 930 行
- `handle_message_set_position_target_local_ned()`：约 1011 行
- `handle_message_set_position_target_global_int()`：约 1127 行

当当前模式是 `GUIDED_NOGPS` 时，这三类消息直接返回，不再覆盖模式 20 的高度起飞任务。

这些处理函数由 Copter 的 `GCS.update_receive` 调度任务运行，当前任务表位于 `ArduCopter/Copter.cpp:210`。因此这部分属于 `AP::scheduler().loop()` 中的 MAVLink 运行时处理，不属于启动初始化阶段。

## 对四旋翼控制链的影响

这次改动没有改动：

- `AC_AttitudeControl`
- `AC_PosControl` 的底层实现
- `AP_Motors` 和四旋翼电机混控
- EKF 源码
- 普通 GUIDED 模式 4
- `takeoff.cpp` 的公共起飞实现

模式 20 只是调用已有的起飞和垂直位置控制接口。四旋翼的电机分配仍然由原来的 Copter 电机混控完成。

## 新增文档和测试文件

以下文件是说明或验证辅助文件，不会直接改变飞控运行逻辑：

- `NOGPS_HEIGHT_LOCAL.md`：模式 20 的接口、参数和风险说明。
- `Tools/autotest/nogps_height_local.py`：本地 TCP SITL 测试脚本。
- `Tools/autotest/run_nogps_height_local.sh`：批量运行测试场景。
- `LOCAL_BUILD_590adad7.md`：MicoAir405v2 板级功能配置说明。
- `PWM7_CAMERA_LOCAL.md`：PWM7 云台接线、参数和安全检查说明。

文档声称之前在另一份 WSL 构建副本中完成过 SITL 和 MicoAir405v2 构建，但当前环境执行 `./waf copter` 时因缺少 `empy==3.3.4` 在 C++ 编译前停止；本次没有独立复现这些构建结果，也没有进行实机试飞或舵机台架验证。

## 建议的优化入口

1. 如果优化“平稳起飞”，优先从 `ArduCopter/mode_guided_nogps.cpp` 入手，再追踪它调用的 `takeoff.cpp` 和 `AC_PosControl`。
2. 把高度范围、速度、加速度、倾角阈值、超时时间和到达判定改成带参数文档的飞控参数。
3. 当前代码检查测距仪健康，但真正的高度控制目标来自 EKF 高度；应增加对当前 EKF 垂直位置源的明确检查。
4. 重新评估传感器失效后直接切 LAND 的策略，因为 LAND 的垂直控制也可能依赖已经失效的估计量。
5. 如果优化云台，重点查看 `AP_Mount_Servo.cpp` 和 `MNT1_*`/`SERVO7_*` 参数；`system.cpp` 只负责启动时设置初始目标。
6. `MAV_CMD_USER_1=31010` 是本地命令，后续增加功能时要避免重复占用。
