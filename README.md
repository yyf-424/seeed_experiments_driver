# B601-DM ROS 2 实验工作区 v1.1.3

[六自由度纠偏](../seeed/SPATIAL_CORRECTION.md)通过 correction_step.checked_step 处理基座系平移和绕当前 TCP 的旋转，按工具半径采样，夹爪保持开度。

[局部 TCP 平移](ros2_ws/src/b601_demos/b601_demos/correction_step.py)接收带反馈的纠偏小步，使用局部 IK、碰撞与速度检查和既有轨迹接口。[仿真与回放](../seeed/GRASP_ENTRY.md)

[原位复测](../seeed/GRASP_RETRY.md)从关节反馈计算实际 TCP 位移。仲裁采纳、TCP 到达和双指可见性分别记录。

[TcpPrimitives](ros2_ws/src/b601_demos/b601_demos/tcp_primitives.py) 的 `prepare` 复用命令行入口的反馈检查与控制权申请。Frame 空爪辨识在已授权会话中通过 `execute` 下发检查过的轨迹，核对 MIT 仲裁的实际采纳编号后释放控制权。命令行的 `run` 仍自行规划。见[实机复测](../seeed/PRIMITIVE_RGBD.md)。

[搬运补观测](scripts/b601_task_execution/container_motion.py)在容器仿真中保存采集时的持物视角。搬运结束缺测时先原地补看，按需短距回看。最终仍由原任务验收。[试验数据与短行程分析](../seeed/CARRY_RECOVERY.md)

[容器仿真](scripts/b601_task_execution/container_sensors.py)区分双指松开和完全脱离。目标已受支撑且仍有开爪阻力时，可用原计划紧邻的撤爪段完成分离后重新验收。[仿真复测](../seeed/RESPONSE_REVIEW.md)

[当前框架](../seeed/README.md) · [设计共识](../seeed/DESIGN.md) · [仿真复现](../seeed/VALIDATION.md)

[TcpStep](ros2_ws/src/b601_demos/b601_demos/tcp_step.py) 表达基座坐标系平移、绕 TCP 的旋转向量和夹爪开度。下层仍使用既有控制器和仲裁。容器模拟器支持根据当前状态重规划。硬件章节提供设备操作背景。

## 组件接口与兼容说明

这套框架用 ROS 2 Humble 和 ros2_control 驱动 B601-DM 六轴机械臂与夹爪。
上层提供本地网页、命令行、Python `TargetClient` 和原生 ROS 2 接口。
MoveIt 2 提供标准位置轨迹规划，MuJoCo 提供动力学仿真。

**控制器目前可用，增益、重力补偿和切换表现仍需细调。**
已完成高刚度跟踪、两档重力补偿、短时低刚度保持和归中失能的基础验收。负载变化、全工作区精度和长期低刚度表现仍待系统评估。
框架支持同帧位置、速度和任务前馈，以及逐轴重力和摩擦补偿。SDK、HTTP 网关和七轴增量脚本可用实测位置计算绝对目标。 [扩展验收](../../v3/B601_experiments/validation/target-web.md#b601_experiments-扩展验收)

框架支持持续外部重力补偿、停更回退和手动切换。普通网页入口默认使用内置重力，外力估计由 `load_api` 启用。外部 API 一键入口同时预设外部高斯重力和夹爪负载辨识。 [启动与切换](#在上层启动时选择重力来源) · [发布记录](CHANGELOG.md)

本版提供基座 TCP 平移与原地旋转、标准 MIT 定时轨迹和可配置的稳态任务积分。 [原语](#tcp-原语组合) · [定时轨迹](#mit-定时轨迹) · [任务积分](#mit-稳态任务积分) · [发布验收](../../v3/B601_experiments/validation/target-web.md#v113-发布复测)

## Frame 应用接入

`seeed/frame/` 是独立构建的 ROS 2 工作区，本次接入使用 Frame 主工作区。应用通过 Frame 提交关节目标或轨迹，订阅关节和相机观测，并调用任务记忆、候选排序和判决端点。Memory 管理 SQLite，独立 Harness 提供任务拆解和试验评审。判决提供方默认通过 TCN 和时序数字复核持续评价抓取。 [构建与运行](../frame/README.md) · [任务接口](../frame/docs/task-interfaces.md) · [Harness 启动](../llm_harness/README.md#ros-2-启动)

从新版 Frame 全栈入口启动时，可在同一份 `events.jsonl` 查看 ROS 诊断、MoveIt 进程输出、MIT 轨迹反馈、仲裁、安全、补偿来源和负载估计。按 Frame goal UUID 可找到下游原生轨迹，点发按 `dispatch_id` 对照。实机电机原始反馈继续通过 `dm_log_csv` 或网页会话采集。 [全框架日志入口](../frame/docs/integration.md#全栈会话日志)

## 任务级执行适配器

`scripts/b601_task_execution` 持有 B601 载荷、托盘几何、RGB-D/关节配对、运动编译后的阶段执行及物理复核。Harness 管规划与任务恢复，Judge 管阶段局部纠偏策略，Memory 筛选和写入已验收的任务经验。B601 提供局部驱动、观测和整单物理验收回执。 [执行架构](docs/framework.md)

## 演示

框架支持电机侧 MIT 重力补偿与变刚度控制。网页可渲染 B601-DM 官方三维模型、连接 MuJoCo 或实机并发送关节目标。

MoveIt 默认为实机、Mock 和 MuJoCo 加载随包安装的 Seeed B601-DM 碰撞网格。TCP 点动和轨迹规划共用这套碰撞几何。 [模型来源](ros2_ws/src/b601_description/assets/b601_dm/README.md)
常用安全防护包括关节限位、超速、过温与反馈异常监测，以及归中确认后的整机失能。

在 ROS 2 Humble 的 MoveIt 2.5.10 上，B601 启动入口自动加载 `move_group` 的退出修复。MuJoCo 和 Mock 已通过规划、执行和正常退出复测。默认带 RViz 启动时，RViz 的退出段错误作为独立已知问题跟踪。 [验收记录](../../v3/B601_experiments/validation/target-web.md#moveit-退出验收)


## 选择使用方式

| 场景 | 入口 |
|---|---|
| 只看网页与官方三维模型 | `./scripts/start_target_web.sh`，打开 [本地控制台](http://127.0.0.1:8765/) |
| 实机 MIT 高刚度、外部高斯重力和夹爪估计 | `./scripts/start_target_web_external.sh`，在网页连接「实机」。 [外部 API 一键启动](#外部-api-一键启动) |
| 演练网页发令与归中 | 在网页手动连接 MuJoCo，发送目标后归中、Disable |
| 按基座坐标系点动 TCP | 网页「TCP 点动」、`tcp_primitives` CLI 或 `/api/tcp_jog`。 [原语用法](#tcp-原语组合) |
| 对比内置重力与高斯模型 | 按各自的启动参数打开 Web，再连接 MuJoCo 物理场景。 [启动命令](#在上层启动时选择重力来源) |
| 跑 MoveIt 与 MIT 定时轨迹 | 加载当前工作区后运行 `ros2 launch b601_moveit_config demo.launch.py`。默认使用 MuJoCo 物理场景。 [启动与接口](#mit-定时轨迹) |
| 跑 mock 位置回路 | `ros2 launch b601_moveit_config demo.launch.py hardware:=mock` |
| 控制真机 | 现场确认后，在网页连接「实机」或在终端运行 [MIT 重力补偿脚本](#快速启动重力补偿)，按所选入口归中并失能 |
| 接入程序或策略 | 用 [TargetClient 或原生 ROS 2](#ros-2-接口) 申请整机控制权并发送六轴与夹爪目标 |
| 查任务经验、提交试验证据或获取分步建议 | 在同一 ROS 域启动 Frame 任务节点、Memory 和 Harness。 [Frame 任务接口](../frame/docs/task-interfaces.md#记忆接入) · [记忆目录与配置](../llm_memory/README.md#当前目录树) |
| 启动 Frame、规划、记忆、排序与抓取判决 | 从 `seeed/` 根目录运行 `./frame/scripts/start_full.sh`，默认启动 MuJoCo，或用 `mode:=attach` 接入已有会话。 [全栈启动说明](../frame/README.md#一键启动全栈) |

## 安装与运行前置条件

本版在 Ubuntu 22.04（x86_64）、ROS 2 Humble 和系统 Python 3.10 上验证。先配置 Humble 的 apt 软件源。见 [ROS 2 Humble 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)。

| 用途 | 所需组件 |
|---|---|
| 从源码完整构建 | ROS 2 Humble、C++17 编译器、CMake、colcon、Python 3.10、PyYAML、xacro、ros2_control、MoveIt 2、`motorbridge` 提供的 `libmotor_abi.so` |
| 网页与官方模型预览 | 当前工作区已构建，浏览器支持 WebGL。在本机可用 HTTP 端口上运行，默认 `127.0.0.1:8765` |
| Mock / MoveIt 2 | ros2_control、轨迹控制器和 MoveIt 2。使用 RViz 时需要图形会话 |
| MuJoCo 后端及仿真回归 | 构建前安装 Python `mujoco`，由 CMake 查找其 C++ 头文件和动态库 |
| B601-DM 实机 | B601-DM、24 V 供电、达妙 USB-CAN 串口桥、对串口有读写权限的用户。探针和 C++ 驱动都使用 `motorbridge` |

在已配置 ROS 软件源的 Ubuntu 22.04 上安装构建和常用运行依赖：

```bash
sudo apt update
sudo apt install \
  ros-humble-desktop ros-humble-xacro \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-ros2controlcli ros-humble-control-msgs \
  ros-humble-moveit ros-humble-moveit-configs-utils \
  ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
  build-essential cmake python3-colcon-common-extensions \
  python3-pip python3-yaml python3-numpy liburdfdom-tools psmisc util-linux

python3 -m pip install --user 'motorbridge==0.4.9'
```

上面给出本版实测的 motorbridge 版本。做 MuJoCo 仿真时，在首次构建前用同一 Python 解释器安装本版验证过的版本。见 [motorbridge](https://pypi.org/project/motorbridge/0.4.9/) 和 [MuJoCo](https://pypi.org/project/mujoco/3.17.0/)。

```bash
python3 -m pip install --user 'mujoco==3.17.0'
```

重力辨识和重新生成物理场景的碰撞凸包需要 `python3-scipy`，绘图工具需要 `python3-matplotlib`。
`./scripts/install_deps.sh core control moveit` 可检查各组 ROS 软件包。

### 构建和首次运行

在检出目录执行：

```bash
./scripts/build.sh
./scripts/verify.sh
./scripts/start_target_web.sh
```

打开本地控制台即可看模型。需要 ROS CLI、Python SDK 或离线回归时，在同一检出目录的新终端加载环境。见 [本地控制台](http://127.0.0.1:8765/)。

```bash
source scripts/ros_env.sh && b601_source_workspace
./scripts/preflight.sh
```

脚本优先查找 `B601_ROS_SETUP`，其次使用已加载的 Humble 环境，或从系统 ROS 软件包找到 `setup.bash`。相对路径从检出目录解析。移动检出后，在新位置重新构建。

### 实机串口和波特率

在工程配置的 `hardware.dm` 下修改 `device` 和 `baudrate`。默认设置如下。见 [统一配置](ros2_ws/src/b601_description/config/b601_project.yaml#L250)。

```yaml
hardware:
  dm:
    device: /dev/ttyACM0
    baudrate: 921600
```

用 `ls -l /dev/serial/by-id/` 查看当前 USB-CAN 设备。有对应条目时，可把 `device` 设置为完整的 `/dev/serial/by-id/...` 路径，以免换 USB 接口后 `ttyACM*` 编号变动。`baudrate` 是电脑到 USB-CAN 桥的串口波特率，需与桥接器设置一致。确认当前用户可读写设备。若设备归属 `dialout` 且当前账号不在该组，可运行 `sudo usermod -aG dialout "$USER"` 后重新登录。

```bash
./scripts/sync_config.py
./scripts/build.sh
./scripts/dm_probe.py
```

探针默认只读。核对反馈后再启动网页实机连接或 MIT 快速启动。两种入口统一读取这个配置，归中停机工具也用该串口。直接调用 `bringup.launch.py` 时，`dm_device:=...` 只覆盖本次的串口设备；波特率仍从配置读取。网页的 `port:=8766` 用于更改 HTTP 监听端口。

真机测试前固定机械臂，清空扫掠范围和夹爪，确认现场可立即急停。在归中位置开始。使能前完成探针回读、只读检查和方向核对。同一串口只运行一个控制程序。
真机夹爪启动位置允许在行程边界外 1 mm 内。边界处理期间 ROS 位置反馈显示相应的端点，进入行程后继续报告实测位置。
常规收工先核对归中再失能。触发急停时由安全节点立即停止。

## 统一配置

工程参数集中在 `ros2_ws/src/b601_description/config/b601_project.yaml`。该文件管理关节与电机参数、
控制和安全门槛、URDF 形状与惯量、MoveIt 规划、仿真场景、演示节点和测试工具。ROS 运行时参数和
脚本命令行选项可覆盖对应默认值。

固定增益、逐轴重力前馈及辨识模型来自 `controllers.mit`。停放位、J4 预置、分段等待、
碰撞检查默认值及归中容差来自 `recenter`。控制器 YAML 和安全配置由该文件生成。

整机运动约束由 `joints.min_pos/max_pos`、`joints.max_velocity`、`joints.max_motor_torque_nm` 和
`target_slew` 提供。手臂速度上限为 6.0 rad/s，夹爪为 0.05 m/s。位置目标的斜率分别为
0.5 rad/s 和 0.5 m/s。MIT 的总输出包括 PD 和前馈。关节端 MIT 在下发前用最新反馈估算
总力矩，电机仍按内部高速闭环计算。温度、总线故障和反馈失效继续触发停机保护。
力矩上限统一填写电机侧 N·m。URDF 的直线关节 `effort` 由 xacro 按传动比换算。

```bash
./scripts/sync_config.py           # 同步生成的 ROS 参数文件和 SRDF 命名姿态
./scripts/sync_config.py --check   # 检查派生文件同步状态
```

修改模型或仿真场景后，先构建并加载工作空间，再生成所需的模型。单独生成物理场景需要 `python3-scipy`。

```bash
./scripts/build.sh
source scripts/ros_env.sh && b601_source_workspace
model="$(mktemp)"
if python3 scripts/gen_mjcf.py > "$model"; then
  cp "$model" ros2_ws/src/b601_mujoco/models/b601_arm.xml
fi
if python3 scripts/gen_mjcf.py --physical-collisions > "$model"; then
  cp "$model" ros2_ws/src/b601_mujoco/models/b601_arm_physical.xml
fi
rm "$model"
./scripts/build.sh
```

位置回路使用 `./scripts/dm_park.sh` 核对归中并失能，`--keep-enabled` 用于只归中核对。
正常停机在实测归中通过后依次停用活动控制器、确认硬件进入 `inactive`、退出 `controller_manager`，最后回读电机状态。
位置回路和关节端 MIT 都使用 `recenter.joints` 的校准停放位。MIT 归中时 J2 实测允许 −0.020 至 +0.001 rad，来自逐轴容差和 `recenter.mit.joint2_feedback_upper_allowance_rad`。J4 上抬时，J2 在这段正向回读余量内按 0 rad 下发保持目标。J3 容差为 ±0.03 rad，J4 为 ±0.02 rad，J1、J5 和 J6 为 ±0.01 rad。

### 电机侧 MIT 归中

实机以 `hardware:=dm dm_enable_motors:=true dm_command_mode:=mit_impedance` 启动时，关节状态广播器和手臂控制器激活后，`b601_mit_recenter` 会等待实测反馈和安全状态，然后自动归中一次。使能前须确认现场可运动。上层在日志出现 `启动归中成功` 后才发送第一个目标。只读启动不执行归中。
默认归中使用关节反馈和控制配置。显式启用 `mit_recenter_check_collisions:=true` 时，应用层归中节点会请求 MoveIt 进行碰撞检查。

归中时，节点先根据反馈判断 J4。
J4 实测高于 −0.10 rad 时，先向负方向移动至少 0.10 rad，并到达 −0.10 rad 或更负；已经达到预置角时保持原角度。
随后 J1、J2、J3、J5、J6 归中，最后 J4 回落。归中前，先让上一位目标发布者结束发令。

**v3 启动自动归中和正常 MIT 收工均默认闭合空爪。** 使能和收工前请在现场确认空爪、闭合路径安全。脚本不自动判断是否持物。六轴实测到位后，已加载的 MIT 夹爪控制器将主动指逐渐收至配置下限 0 m。复核六轴和夹爪稳定后才报告成功。失败时保持现场并核查，未成功的归中不会进入计划失能。急停流程不等待闭合。

如需保留开口，启动时为 bringup 指定 `mit_recenter_close_gripper:=false`，停机时使用 `--skip-gripper`。这两个选项分别控制各自阶段。单独的六轴归中服务、网页手动归中、位置模式及 `--keep-enabled` 维持原行为。

从终端调用时，`ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY` 要与运行中的后端一致。`start_mit_gravity.sh` 默认使用域 211。网页启动后端时沿用网页终端的 ROS 域。网页托管的实机可在页面先「一键归中」，到位后点「Disable」完成停机并恢复预览。

```bash
# 只归中并保持电机使能
./scripts/dm_park.sh --mit --keep-enabled

# 确认空爪和路径安全后，归中、闭合、复核并失能
./scripts/dm_park.sh --mit

# 仅六轴归中复核并失能，保留当前开口
./scripts/dm_park.sh --mit --skip-gripper

# 从其他 ROS 2 节点或命令行单独触发归中
ros2 service call /b601_mit_recenter/recenter std_srvs/srv/Trigger '{}'
```

## 电机侧 MIT

手臂只有三套现行增益，统一维护在 `b601_project.yaml` 的 `controllers.mit`。夹爪共用一套纯 PD。

| 使用阶段 | J1–J6 Kp | J1–J6 Kd |
|---|---|---|
| 无重力补偿纯 PD | 115 / 265 / 190 / 200 / 36 / 28 | 5 / 5 / 5 / 3.4 / 1.2 / 0.82 |
| 重力补偿高刚度跟踪 | 115 / 120.025 / 120.025 / 30 / 18 / 28 | 5 / 5 / 5 / 2.8 / 1.6 / 0.65 |
| 重力补偿低刚度保持 | 57.5 / 60.0125 / 60.0125 / 15 / 9 / 14 | 1 / 1 / 1 / 0.56 / 0.32 / 0.13 |

`mit_gravity_compensation` 默认关闭，使用纯 PD。启用软硬刚度切换时从高刚度起步，首个目标完成且六轴连续到位 3 秒后降档，收到新目标再升档。每轴按相邻目标位移的 5% 计算到位误差带，上限为 0.05 rad。重力补偿档的下限为 J3 0.03 rad、J4 和 J5 0.02 rad、其余轴 0.01 rad。纯 PD 的六轴下限均为 0.01 rad。低档逐周期采用实测位置作为位置参考。重力补偿配置的两档共用实机辨识重力模型，高档沿用 J2–J5 的前馈比例，低档保留全轴重力比例。低档默认使用高档的 50% Kp 和 20% Kd。

每次启动可用 `mit_stiffness_switching:=true` 开启软硬刚度切换，或用 `mit_stiffness_switching:=false` 保持高刚度。`auto` 沿用所选控制器配置。启动日志显示实际选择。内置重力补偿由后端和 `mit_gravity_compensation` 配置，上层可独立选择外部重力 API。 [上层来源选择](#在上层启动时选择重力来源)

### 快速启动重力补偿

先核对 [实机串口和波特率](#实机串口和波特率)。ROS 域和控制选项在 [MIT 启动脚本](scripts/start_mit_gravity.sh) 顶部配置。默认使用真机电机侧 MIT、重力补偿和 `ROS_DOMAIN_ID=211`。默认会使能电机并自动归中，现场确认后再执行。只读检查用 `--read-only`。悬空恢复另用 `--recover`，关闭自动归中。详见 [v3 真机 MIT 交接与离线验证](docs/mit-handoff.md)。

脚本顶部的 `MIT_STIFFNESS_SWITCHING` 默认 `false`，重力补偿运行于高刚度档。

```bash
./scripts/start_mit_gravity.sh
```

真机脚本提交用户级临时服务后返回。使用 `journalctl --user -u b601-v3-mit.service` 核实首组保持帧和控制器状态。看到 `启动归中成功` 后，在第二个终端进入同一检出目录，加载工作区环境，按脚本顶部的值设置 ROS 域。下面向手臂发送一次已实测姿态，`position` 按 J1–J6 顺序填写绝对角度，单位为 rad。

```bash
source scripts/ros_env.sh && b601_source_workspace
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=211

python3 scripts/dm_mit_move.py --set \
  'joint1=0.36171661,joint2=-0.36209808,joint3=-0.37163483,joint4=-0.38040863,joint5=0.37049042,joint6=0.36133514'
ros2 topic echo /b601_safety/status --qos-durability transient_local
```

开启软硬刚度切换时，可在 `limit_profile` 变为 `low_stiffness` 后开始记录低档保持。收工时先退出状态查看，再从同一 ROS 域的第二个终端运行 `./scripts/dm_park.sh --mit`，完成实测归中、失能和回读。控制器管理器退出后临时服务收尾，再核实七路失能反馈和串口释放。

### 安全档位与只读检查

驱动激活和两档急停共用 `safety.angle` 的位置边界，各端从实测端点向外扩展全行程的 5%。夹爪从动指的边界由主动指镜像。手臂的实测超速急停阈值为常规档 `6 rad/s`、低刚度档 `10 rad/s`。两档的夹爪急停阈值由 `safety.velocity.gripper_estop_m_s` 指定，主动指和从动指均为 `0.25 m/s`，速度警告从 `0.20 m/s` 开始。常规档超过急停阈值触发，低刚度档达到阈值即触发。夹爪的命令速度上限为 `0.05 m/s`。`/b601_safety/status` 的 `limit_profile` 显示当前速度档。

既有回读记录的 4310 `VMAX` 为 `30 rad/s`，按夹爪比例 `0.01 m/rad` 换算，反馈满量程约为 `0.30 m/s`。

以下命令只读取真机反馈。使能和运动需要现场确认。

```bash
ros2 launch b601_bringup bringup.launch.py hardware:=dm \
  dm_command_mode:=mit_impedance mit_gravity_compensation:=true \
  dm_enable_motors:=false use_rviz:=false
```

仿真回归使用相同高低增益，夹具的前馈系数由 MuJoCo 模型质量和质心计算。检查 5% 跟踪误差带、自动降档和低档 5 秒的关节变化。JSON、CSV 和启动日志存放在 `.verify/`。

```bash
source scripts/ros_env.sh && b601_source_workspace
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=214 python3 scripts/sim_mit_ros.py \
  --gravity-varstiff-switch-test --tag varstiff_switch
```

修改统一配置后运行 `./scripts/sync_config.py` 并重新构建。早期实验参数可从历史标签查看。

## 6+1 MIT 真机复测

碰撞复测默认使用随 `b601_description` 安装的 Seeed B601-DM URDF 和碰撞网格。历史实测使用同一上游提交。可通过 `B601_VENDOR_DESCRIPTION` 指定另一份厂商 `rebotarm_bringup` 目录。见 [模型来源](ros2_ws/src/b601_description/assets/b601_dm/README.md)。

```bash
./scripts/hw_mit_five_poses.sh --simulate
./scripts/hw_mit_five_poses.sh --probe
./scripts/hw_mit_five_poses.sh --readonly
```

仿真结果只用于评估控制器稳定性。真机复测以现场确认、探针和只读回读为准。
确认探针回读的七台电机处于 MIT 模式，方向已核对，机械臂与夹爪均处于配置的停放范围。
现场确认后执行。入口先检查厂商网格碰撞，再从小幅动作开始。

```bash
./scripts/hw_mit_five_poses.sh --execute
```

真机复测使用整机的关节速度限幅、总力矩限幅和目标斜率。
日志、CSV 和判定写入 `.verify/mit_hardware_five_poses/`。需要在试验中途停止发新目标并尝试安全归中时，
在输出目录创建 `HOLD_HARDWARE`；遇到危险立即使用现场急停。参数集中在
`ros2_ws/src/b601_description/config/b601_project.yaml`，改后执行 `./scripts/sync_config.py` 和构建。

v0.2.1 的纯 PD 真机五姿态记录可离线重算。

```bash
mkdir -p .verify
git show v0.2.1:validation/results.json > .verify/mit-v0.2.1-results.json
source scripts/ros_env.sh && b601_source_workspace
python3 scripts/mit_five_poses.py --score-hardware .verify/mit-v0.2.1-results.json
```

历史位置回路的复测入口见 [pos_vel 流程](../../v3/B601_experiments/validation/pos-vel.md)。

## MIT 目标仲裁与网页

上层架构、MuJoCo 双场景复测、实机覆盖和复现命令见 [上层框架验收](../../v3/B601_experiments/validation/target-web.md)。

MIT bringup 启动 `b601_target_arbiter` 和 `b601_target_bridge`，
根据实际加载的控制器配置建立内部路由。手动工具、分段归中、仿真与真机五姿态脚本、浏览器
和外部策略共用整机仲裁入口。同一时刻只授予一个整机会话，默认启动时没有来源持有控制权。
仲裁向各组发布 `/<控制器>/authorized_target`，转发节点是 `/<控制器>/joint_target`
的唯一正常发布者。转发节点从
`/<控制器>/state` 读取主线控制器的目标序号，在 `/<控制器>/target_applied` 回报采纳编号。
位置模式使用 JTC 的 `FollowJointTrajectory` 接口。

### MIT 定时轨迹

此接口在 `ca73e33` 接入。MuJoCo 已验证 MoveIt 规划与执行、取消和撤销后持位。实机双轴 action 成功，六轴复测因 J2 终点误差超容差返回失败，J3 沿途欠跟踪最明显。 [仿真与实机验收](../../v3/B601_experiments/validation/target-web.md#mit-定时轨迹复测)

加载本工作区后运行 `ros2 launch b601_moveit_config demo.launch.py`。默认调用现有 MuJoCo 物理场景启动入口，使用场景配套的 MIT 重力补偿。MoveIt 的 Plan & Execute、点到点示例、多点轨迹和夹爪示例共用 `/b601_mit_trajectory/follow_joint_trajectory`。原生 ROS 2 和 SDK 客户端也可通过同一标准 action 提交 `JointTrajectory`。已有 `TargetClient` 点发和流式接口仍可直接使用。

后端已经用现有实机 MIT 脚本启动并完成归中时，在同一 ROS 域加载 `ros2 launch b601_moveit_config move_group.launch.py hardware:=dm`。这个入口挂接 MoveIt 和轨迹执行器。只需要 action 时，在已运行的 MIT 后端上启动 `ros2 run b601_demos mit_trajectory`。复用已有执行器时，给 MoveIt 入口传入 `start_mit_trajectory:=false`。

执行器按轨迹时间插值，以现有手动 MIT 工具的发布频率发送参考。单条轨迹可同时包含手臂和夹爪。终点要求两组控制器采纳，并核对实测关节误差。请求未指定终点位置容差时，使用对应 MIT 档的到位误差带上限 `settle_band_max`，当前手臂为 `0.05 rad`，夹爪为 `0.0025 m`。请求显式指定容差时使用请求值。取消使用现有实测持位机制。重力补偿和刚度由下层控制器的启动配置决定。

用 `trajectory_mode:=pos_vel` 显式使用 JTC。`hardware:=mock` 默认映射到位置模式。运行 ROS 示例时，可用 `-p controller:=b601_arm_controller` 或 `-p controller:=b601_gripper_controller` 选择位置 action。

#### 在轨迹模式中选择外部 API

先用原有入口启动开启重力补偿的 MIT 后端。在同一 ROS 域、完成工作区环境加载后，单独启动轨迹执行器并指定高斯模型。以下命令从实验主工作区根目录运行。

```bash
PYTHONPATH="$PWD/../gravity_identification${PYTHONPATH:+:$PYTHONPATH}" \
  ros2 run b601_demos mit_trajectory --ros-args \
  -p gravity_source:=external \
  -p gravity_api:=neural_network.feedforward:GaussianFeedforward.load
```

MoveIt 挂接时传 `start_mit_trajectory:=false` 复用该执行器，`hardware` 取现有后端。可在同一域单独启动负载节点并订阅 `/b601_load/estimates`。同一后端的 TCP 原语和定时轨迹共用控制权。 [负载节点](#不开网页时读取夹爪估计) · [联合复测](../../v3/B601_experiments/validation/target-web.md#非-web-上层与-mit-仲裁联合复测)

#### 结束轨迹会话

先等当前轨迹结束，或取消并核对持位。对实机在同一 ROS 域运行 `./scripts/dm_park.sh --mit`，确认实测归中、硬件进入 `inactive`、控制器管理器退出及失能后回读，再退出其余 launch。网页托管实机时在页面依次执行归中和 Disable。 [实机归中与失能](#电机侧-mit-归中)

### 在网页选择运行后端

```bash
./scripts/build.sh
./scripts/start_target_web.sh
```

打开 [本地目标控制台](http://127.0.0.1:8765/)，页面会默认加载随包安装的 B601-DM 官方 STL，显示默认姿态。脚本启动网页和预览模型发布器，URDF 发布到 `/b601_preview/robot_description`，预览姿态来自项目配置。需要另一个端口时运行 `./scripts/start_target_web.sh port:=8766`。

在网页选择 MuJoCo 或实机后，「软硬刚度切换」默认关闭。连接前可选开启或按后端默认。连接后状态栏显示实际使用的设置及当前刚度。可用 `./scripts/start_target_web.sh mit_stiffness_switching:=true` 将网页首次选择预设为开启。

后端区域分别显示重力和摩擦补偿的实时来源。部分关节使用外部数据时显示「混合」并列出这些关节。重力补偿开启时，持续更新的外部值生效，停更时回到内部。关闭时网页显示「已关闭」。摩擦覆盖沿用位置目标帧的时效。显式传入的零值仍标记为外部来源。

重复运行会显示已有控制台的地址并返回终端。要退出控制台，在最初启动它的终端按 `Ctrl+C`。端口被其他服务占用时，启动命令会提示选择空闲端口。

需要关节反馈时，在「运行后端」选择模式，再点击「连接」。启动终端与目标客户端须使用相同的 ROS 域。网页收到后端的模型和关节反馈后切换到实测姿态。页面连接实机后，收工先按下文完成归中和 Disable，再结束启动脚本。

- **Mock** 是网页的空操作，页面保持空闲。
- **MuJoCo** 启动 MIT 控制器，默认关闭重力和物理碰撞。需要模拟重力时，连接前在
  「MuJoCo 物理模式」选择「开启重力与碰撞」，同时启用地面接触和机械臂自碰撞。
  内置物理场景使用专用 MIT 配置，手臂按模型质量和质心做重力前馈，默认保持高刚度跟踪。
- **实机** 使用项目串口与电机侧 MIT 重力补偿。网页默认保持高刚度，连接前可选择软硬切换。点击连接会使能电机，请按项目规程先确认现场。
  连接只启动底层控制并以进入时的实测位置作为初始参考。上层目标和自动归中需要独立操作。
  关闭浏览器不会停止 bringup。

实机或 MuJoCo 连接期间，后端选择锁定。点击「一键归中」，等六轴实测到位后点击「Disable」。
页面确认整机已失能并退出当前 bringup 后，可以手动选择下一个后端。
网页右上角显示驱动回读的刚度档位。低档确认前显示高刚度，控制器未激活或反馈中断时显示刚度待回读。

从命令行启动 `hardware:=mujoco` 也默认同时关闭重力和物理碰撞，传入
`mujoco_scene:=physical` 可同时开启。回归夹具仍可通过 `mujoco_model` 指向自定义模型。
物理场景独立加载 `b601_arm_physical.xml`，其中 `link1`、`link3`、`link5` 的接触几何使用随包的 Seeed 碰撞 STL 凸包。
物理场景的一键归中使用 `recenter.joints` 的标定停放位。六轴实测到位后才允许 Disable。

连接就绪后，可手动指定权威来源及发送目标。也可通过 `use_target_web:=true`
随既有 MIT bringup 启动同一页面，此时页面显示该后端。

#### 网页外力估计

外力估计默认关闭。显式指定 `load_api` 后，启动脚本拉起 `b601_load`，网页在机械臂视图上方显示外力大小（N）和 `base_link` 下的 X/Y/Z 分量。有效非零力用三维箭头标在对应作用点。

##### 启动、清零与读取

```bash
./scripts/build.sh
./scripts/start_target_web.sh load_positions:=gripper \
  load_api:=b601_demos.contact_load_provider:create_provider
```

启用后默认显示 `gripper`。示例工厂调用 `load_identification` 的物理观察器。要用新版夹爪 API，可指定 `load_api:=b601_load_id.gripper_load_api:create_provider`。启动脚本从当前检出目录向上寻找 `load_identification`，也可以用 `B601_LOAD_ROOT` 指定该仓库的路径。这两个工厂都需要该仓库及其 Python 依赖。

新版夹爪 API 根据关节反馈力矩与空载重力基线的差异估计夹爪处的等效力。加减速产生的惯性力矩也会进入估计，运动中的读数因此可能在空载时非零。该 API 可用理论重力基线直接开始估计。需要修正空载偏差时，在夹爪空载、机械臂静稳时调用清零服务。

打开 [本地控制台](http://127.0.0.1:8765/)，连接 MuJoCo，或按项目约定取得现场确认后连接实机。显示「待空载清零」时，在相同 ROS 域的另一个终端加载环境。在姿态稳定且无外加负载时调用清零服务。示例中的物理观察器采集约 1 秒空载反馈，每个刚度档独立保存参考。等网页显示「未检测到外力」后即可观察读数。

```bash
source scripts/ros_env.sh && b601_source_workspace
ros2 service call /b601_load/tare std_srvs/srv/Trigger '{}'
ros2 topic echo /b601_load/estimates --qos-reliability best_effort
curl -s http://127.0.0.1:8765/api/load
```

| 状态 | 含义或处理方式 |
|---|---|
| `waiting_node` / `waiting_feedback` | 等待负载节点或关节反馈。核对后端是否已启动，以及两端的 ROS 域。 |
| `uncalibrated` / `taring` | 当前刚度档需要空载清零，或正在采集空载参考。 |
| `no_contact` | 估计器的输出为零，方向为空。 |
| `estimated` | 估计器给出有效力向量。夹爪网络输出等效力，读数可含运动惯性。 |
| `ambiguous` / `residual_only` | 方向或作用点存在歧义，或所选作用点无法解释观测到的力矩残差。 |
| `provider_error` | 检查 `load_api`、模块搜索路径和负载节点日志。 |

MIT bringup 通过 `use_target_web:=true` 启动网页时，用 `target_web_load_api:=module:factory` 同时启动估计节点。可选的 `target_web_load_positions` 默认是 `gripper`。使用上述工厂时，将 `load_identification` 的检出目录加入 `PYTHONPATH`。

##### 不开网页时读取夹爪估计

后端已启动时，在相同 ROS 域单独运行 `b601_load`。以下命令从实验工作区根目录执行。

```bash
source scripts/ros_env.sh && b601_source_workspace
B601_LOAD_ROOT=/path/to/seeed/load_identification
PYTHONPATH="$B601_LOAD_ROOT${PYTHONPATH:+:$PYTHONPATH}" \
  ros2 run b601_demos load_node --ros-args \
  -p load_positions:=gripper \
  -p load_api:=b601_load_id.gripper_load_api:create_provider
```

在另一终端加载相同环境后，订阅 `ros2 topic echo /b601_load/estimates --qos-reliability best_effort`。在 MIT 后端上，TCP CLI、SDK、原生 ROS 2、MIT 归中和 MoveIt 标准轨迹可与独立负载节点同时运行。显式选择 `pos_vel` 的 MoveIt 也可读取估计。 [MIT 联合复测](../../v3/B601_experiments/validation/target-web.md#非-web-上层与-mit-仲裁联合复测)

##### 位置与参考系

启动时按逗号列出位置，例如 `load_positions:=upper_arm,forearm,wrist,gripper`。作用点取自现有辨识候选点，以下坐标单位为米。

| 位置参数 | 作用点参考系 | XYZ |
|---|---|---|
| `upper_arm`（大臂） | `link2` | `[-0.135, 0.035, -0.030]` |
| `forearm`（小臂） | `link3` | `[0.120, -0.045, -0.030]` |
| `wrist`（腕部） | `link4` | `[0.068, -0.060, -0.030]` |
| `gripper`（夹爪） | `end_link` | `[-0.090, 0.033, 0.025]` |

ROS 2 消息 `b601_target_interfaces/msg/LoadEstimates` 用测量时间和 `header.frame_id=base_link` 标记所有力向量。每个作用点有自己的连杆坐标系和 `force_valid`。HTTP `GET /api/load` 与 `GET /api/state` 的 `load` 字段提供相同结构，包含 `stamp_ns`（纳秒字符串）、`frame_id` 和按位置索引的 `estimates`。有效读数包括 `force_n`、`magnitude_n` 与单位方向 `direction`，零力无方向。待清零、方向不可观测、候选点歧义或断流时，力向量、大小和方向均为 `null`。断流后 `stamp_ns` 也为 `null`。负载显示关闭时，整个 `load` 值为 `null`。

以下为 `GET /api/load` 的夹爪合成外力示例。

```json
{
  "frame_id": "base_link",
  "stamp_ns": "1795706025768619388",
  "api": "b601_demos.contact_load_provider:create_provider",
  "positions": ["gripper"],
  "estimates": {
    "gripper": {
      "status": "estimated",
      "link": "end_link",
      "point_xyz_m": [-0.09, 0.033, 0.025],
      "force_n": [4.0, -6.0, -8.0],
      "magnitude_n": 10.7703,
      "direction": [0.3714, -0.5571, -0.7428]
    }
  }
}
```

##### 替换辨识 API

通过 `load_api:=module:factory` 选择工厂，在 `PYTHONPATH` 中提供对应模块。工厂接收 `dict[str, LoadSite]`，返回对象提供 `estimate(feedback, robot_description)`。参数是 `DynamicJointState` 与后端 URDF 文本（首次收到前为 `None`），返回按位置索引的 `LoadReading(status, force_n)`。力向量使用 `base_link` 的 XYZ，单位 N，符号为施加在机械臂上的力。可选方法 `tare()` 开始空载清零并返回提示字符串。类型定义位于 `b601_demos.load_api`。框架允许各点分别报告读数。物理观察器按单一外力假设辨识候选点，多个候选点或方向无法区分时报告不确定。实机测力精度待现场核对。 [网页负载估计复测](../../v3/B601_experiments/validation/target-web.md#网页负载估计复测)

### MuJoCo 网页回归夹具

```bash
source scripts/ros_env.sh && b601_source_workspace
python3 scripts/test_target_arbitration.py --web
```

运行 `python3 scripts/test_target_arbitration.py` 执行隔离仲裁回归。加 `--physical` 验证物理场景两个起始姿态的归中与失能门控。详见 [复测步骤](../../v3/B601_experiments/validation/target-web.md#复测)。

浏览器打开 [本地目标控制台](http://127.0.0.1:8765/)，可以指定网页、外部策略或其他来源名。
指定 `web` 后，可用滑块或数值框编辑同一列表中的七个关节，点击「发送七关节目标」提交。
页面同时显示指定来源、当前会话持有者、实时反馈和整机回执。
三维视图使用运行中的 URDF 和关节反馈。实测模型保留 B601 的外观配色，青色模型显示
最近下发的目标或待发送预览，视图下方显示两者的末端 XYZ 坐标。拖动旋转，滚轮缩放，
「复位视角」回到初始视角。网页默认使用工作区内的官方 STL，关节树和姿态来自项目 URDF 与关节反馈。可用 `B601_VENDOR_DESCRIPTION` 选择另一份厂商目录。见 [随包模型资源](ros2_ws/src/b601_description/assets/b601_dm/README.md)。
宽窗口并排展示模型与关节控制，窄窗口滚动关节列表时，模型固定在屏幕上方。
在三维视图点选 TCP，按住 Ctrl 沿当前视角平面拖动。页面按 URDF 逆解末端位置并填入同一列表，
保留第七个关节的目标值。青色模型显示待发送预览，点击同一个「发送七关节目标」按钮执行。
指定外部来源后由相应客户端申请和发送目标。点击「释放控制权」清除指定来源及现有会话。
用上述 MuJoCo 夹具时，在网页指定 `manual`，再从第二个终端发送 J1 目标。其他关节由客户端用当前反馈补齐。

```bash
source scripts/ros_env.sh && b601_source_workspace
export ROS_DOMAIN_ID=227 ROS_LOCALHOST_ONLY=1
python3 scripts/dm_mit_move.py --set 'joint1=0.035'
```
点击「一键归中」会调用现有 ROS 归中服务并显示执行结果。当前网页持有控制权时，它会先交还会话。
若当前由外部来源持有或指定给外部来源，先在控制台释放该来源，再点击归中。
归中沿用现有的 J4 上抬、其余轴归中和 J4 回落流程。三维目标模型跟随各段实际下发的目标，
执行结束后恢复未发送的草稿预览。列表中的第七关节显示为 `gripper`。
退出前释放控制权。这个入口启动本地零重力 MuJoCo 夹具，夹爪使用仿真测试增益，整机安全节点仍启用。
服务只在本机回环地址监听。常规 MIT bringup 可通过 `use_target_web:=true` 启动同一页面。

### ROS 2 接口

| 端点（前缀 `/b601_target_arbiter`） | 类型 | 用途 |
|---|---|---|
| `/set_authority` | `b601_target_interfaces/srv/SetAuthority` | 指定整机权威的来源名。切换时撤销旧会话，传空字符串清除指定并释放当前会话 |
| `/select_source` | `b601_target_interfaces/srv/SelectSource` | 以来源名申请整机会话，成功返回私有 `session_id` 和公开 `session` |
| `/release_source` | `b601_target_interfaces/srv/ReleaseSource` | 持有者释放整机会话，已指定的来源可以再次申请 |
| `/release_web_for_recenter` | `b601_target_interfaces/srv/ReleaseSource` | 网页凭当前私有会话令牌交还自身会话和网页来源指定 |
| `/revoke_source` | `b601_target_interfaces/srv/RevokeSource` | 操作者按公开会话编号撤销指定会话 |
| `/renew_source` | `b601_target_interfaces/srv/RenewSource` | 维持现有会话，接受新目标也会续期 |
| `/set_target` | `b601_target_interfaces/srv/SetTarget` | 接收完整七关节目标，返回仲裁结果和转发编号 |
| `/set_mit_target` | `b601_target_interfaces/srv/SetMitTarget` | 接收同帧的目标及可选外部重力、摩擦前馈 |
| `/source_heartbeat` | `std_msgs/msg/String` | 低开销续期，`data` 为私有 `session_id` |
| `/target` | `b601_target_interfaces/msg/TargetFrame` | 流式提交七关节目标，按会话内序号递增 |
| `/mit_target` | `b601_target_interfaces/msg/MitTargetFrame` | 流式提交带外部补偿的目标，与 `/target` 共用序列号 |
| `/status` | `std_msgs/msg/String` | JSON，包含指定来源、当前来源、公开会话号、最近七关节目标、整机采纳编号和掉线持位状态 |

未指定来源时，第一个申请成功的客户端持有整机控制权。手动指定后，只有名称匹配的客户端可以申请。
每帧包含七个关节名和位置，可同时提交七个速度和七个任务前馈。原生 ROS 2 使用
`TargetFrame.target` 中的 `name`、`position`、`velocity` 和 `effort`，其中 `effort` 承载 `tff`。

| 目标量 | `joint1` 至 `joint6` | `finger_left` |
|---|---|---|
| 位置 | rad | m |
| 速度 | rad/s | m/s |
| `tff` | N·m | N |
| `gravity_ff`、`friction_ff` | N·m | N |

每帧省略 `tff` 时，外部任务前馈立即归零。MIT 前馈为重力、摩擦、外部任务前馈和控制器的任务积分力矩之和。
原 `~/task_torque` 的发送方可迁移到同一目标帧的 `JointState.effort`，由整机会话与序号统一仲裁。
非零任务前馈在最近一次目标采纳后默认有效 0.5 秒。只发会话心跳时，该项仍按时归零。

[MIT 轨迹执行器](ros2_ws/src/b601_demos/b601_demos/mit_trajectory.py) 对从起点开始所有采样点均显式指定相同负向夹爪前馈、其余关节前馈为零且末速度为零的轨迹，在等待末点到位时按夹爪前馈超时的三分之一刷新末点。取消、失败、到位退出或失去控制权后不再由该轨迹续发。轨迹之间的静止预紧由应用通过 Frame 管理。未修改增益、限幅、到位容差或看门狗。
SDK 支持局部编辑，首次用实测反馈补齐七关节，后续沿用同一会话已发出的其它位置。
`set_joints(..., velocities={...}, tff={...})` 按名称传入可选量，省略的关节取零。
会话令牌用于命令和释放，状态话题只公布独立的公开编号。`last_forwarded` 包含已转发的 `position`、`velocity`、`tff`、`gravity_ff` 和 `friction_ff`，可用 `last_applied_id` 对照两组控制器的采纳编号。ROS 域内的应用应部署为可信节点，
若需隔离未经授权的参与者，由部署端设置 DDS/SROS2 发布与服务权限。

### MIT 稳态任务积分

控制器在位置参考完成斜坡、目标速度归零且当前目标会话仍有效时，按关节积分位置误差。积分附加力矩随同一个 MIT 帧发送。下一条已采纳目标、会话结束、进入低刚度等待档或停用控制器时，积分清零。归中使用原有控制律。

默认增益和限幅都是零。在所用 MIT 控制器 YAML 的 `b601_mit_arm.ros__parameters` 下填写以下数组即可只启用 J3。顺序对应 `joints`。Ki 的手臂单位为 N·m/(rad·s)，幅值限幅单位为 N·m。限幅在配置控制器时读取，Ki 支持运行时调整。

```yaml
task_integral_limit: [0.0, 0.0, 2.0, 0.0, 0.0, 0.0]
task_integral_ki:    [0.0, 0.0, 30.0, 0.0, 0.0, 0.0]
```

```bash
ros2 param set /b601_mit_arm task_integral_ki '[0.0, 0.0, 30.0, 0.0, 0.0, 0.0]'
ros2 topic echo /b601_mit_arm/task_integral
```

### 实验配置 J3 Ki=38

六轴手动 TCP 点动参数保存为独立 YAML。该配置保持高刚度，J3 的 Ki 为 38、积分幅值为 2.0 N·m。默认控制器的积分增益与幅值为零。 [参数片段](../../v3/B601_experiments/validation/experiments/2026-11-27-tcp-ki38.yaml) · [实机对照](../../v3/B601_experiments/validation/target-web.md#mit-任务积分与-j3-ki38-实机记录)

在新终端从当前检出目录加载环境，再将实验参数叠加到本次 Web 启动所用的实机 MIT 配置。

```bash
source scripts/ros_env.sh && b601_source_workspace
python3 - <<'PY'
from pathlib import Path
from shutil import copytree, ignore_patterns

import yaml
from ament_index_python.packages import get_package_share_directory

package = "b601_bringup"
config = Path("config/b601_mit_controllers_gravity.yaml")
share = Path(get_package_share_directory(package))
patch = Path("validation/experiments/2026-11-27-tcp-ki38.yaml")
params = yaml.safe_load((share / config).read_text())
arm = params["b601_mit_arm"]["ros__parameters"]
arm.update(yaml.safe_load(patch.read_text())["b601_mit_arm"]["ros__parameters"])

overlay = Path(".verify/tcp-ki38-overlay")
overlay_share = overlay / "share" / package
copytree(share, overlay_share, dirs_exist_ok=True, ignore=ignore_patterns(config.name))
output = overlay_share / config
output.write_text(yaml.safe_dump(params, sort_keys=False))
marker = overlay / "share/ament_index/resource_index/packages" / package
marker.parent.mkdir(parents=True, exist_ok=True)
marker.touch()
PY
```

在同一终端启动预览。将 `seeed_root` 改为两个外部辨识项目所在的目录。网页内连接实机前按项目约定完成现场确认，收尾先归中再 Disable。

```bash
seeed_root=/path/to/seeed
export ROS_DOMAIN_ID=202 ROS_LOCALHOST_ONLY=1
export AMENT_PREFIX_PATH="$PWD/.verify/tcp-ki38-overlay:$AMENT_PREFIX_PATH"
export PYTHONPATH="$seeed_root/gravity_identification:$seeed_root/load_identification${PYTHONPATH:+:$PYTHONPATH}"
export B601_WEB_RECORD_DIR="$PWD/.verify/web-recordings/ki38-$(date +%Y%m%d-%H%M%S)"
export ROS_LOG_DIR="$B601_WEB_RECORD_DIR/ros"
mkdir -p "$ROS_LOG_DIR"
ros2 launch b601_demos target_web.launch.py \
  port:=8940 mit_stiffness_switching:=false \
  gravity_source:=external gravity_api:=neural_network.feedforward:GaussianFeedforward.load \
  load_positions:=gripper load_api:=b601_load_id.gripper_load_api:create_provider
```

打开 [实验预览](http://127.0.0.1:8940/)。实机连接后可用 `ros2 param get /b601_mit_arm task_integral_ki` 核对六轴增益。网页会话日志与实机驱动 CSV 写入 `B601_WEB_RECORD_DIR`。

### 相对关节目标

上层 SDK 或 HTTP 网关读取各自最新且完整的 `/joint_states`，按关节计算 `q_target = q_measured + Δq`。未指定关节的增量按零处理。`joint1` 到 `joint6` 用 rad，`finger_left` 用 m。仲裁只接收七关节绝对目标，判定会话权威、校验并转发。

网页已连接后端且控制权空闲时，可按 J1–J6、主动夹爪的顺序在终端输入七个增量。下面发送一次 J1 `+0.03 rad`，脚本会输出合成后的目标和转发编号，并释放会话。网页使用其它端口时可传 `--port`。

```bash
./scripts/send_joint_deltas.py 0.03 0 0 0 0 0 0
```

已经取得整机会话的 Python `TargetClient` 可以按名称点发或流式发送增量。

```python
dispatch_id = client.set_joint_deltas({"joint2": -0.02, "joint4": 0.03}, timeout=3.0)
```

流式客户端可调用 `client.publish_joint_deltas(deltas)`。原生 ROS 2 客户端先订阅 `/joint_states` 并自行换算，再使用上表的绝对目标接口。每个新帧都以当时的实测位置起算。连续发送同一非零增量会继续生成新的目标。SDK 和 HTTP 的增量快捷入口使用默认速度参考与内部补偿配置。

HTTP `POST /api/delta_target` 接收 `session_id`、递增的 `sequence` 和按关节名索引的 `deltas`。成功响应包含 `dispatch_id` 和合成后的 `positions`。反馈不齐或过期时上层拒绝计算。绝对目标沿用既有位置范围校验。

### TCP 原语组合

[平移原语](#tcp-平移原语组合)与[原地旋转](#tcp-原地旋转)可在同一序列中执行。

#### TCP 平移原语组合

使用 `ros2 run b601_demos tcp_primitives`。在 `base_link` 下定义六个方向。
`forward` / `backward` 对应 ±X，`left` / `right` 对应 ±Y，`up` / `down` 对应 ±Z。
每个方向后跟距离（mm），最小输入为 0.1 mm。组合从当时的关节反馈求出 `end_link` 位姿，依次叠加同一基座系中的位移，每段保持起始工具姿态。

在已运行 MoveIt 的同一 ROS 域内加载当前工作区。默认只规划并输出各段目标。

```bash
source scripts/ros_env.sh && b601_source_workspace
ros2 run b601_demos tcp_primitives forward 0.1
ros2 run b601_demos tcp_primitives forward 20 left 20 backward 20 right 20
```

在已运行的隔离 MuJoCo MIT 会话中可显式执行。控制权空闲时使用 `tcp_primitives` 来源。
命令先规划完整组合，再经同一个整机目标会话依次发送各段采样点，维持起始夹爪开度目标。
每段完成发送后等待两组控制器回执和既有稳定等待时间，再输出关节反馈推算的 TCP 位移。

```bash
ros2 run b601_demos tcp_primitives --execute forward 20 left 20 backward 20 right 20
```

执行时可显式选择重力补偿来源。使用外部高斯工厂时，先将 `gravity_identification` 检出目录加入 `PYTHONPATH`，并启动已开启重力补偿的 MIT 后端。

```bash
ros2 run b601_demos tcp_primitives --execute --gravity-source internal forward 3 rotate_z 3
ros2 run b601_demos tcp_primitives --execute --gravity-source external \
  --gravity-api neural_network.feedforward:GaussianFeedforward.load forward 3 rotate_z 3
```

省略来源选项时沿用当前生效的重力补偿。显式选择外部来源时，CLI 在控制会话内刷新重力样本，退出后按现有时效回退到内部。夹爪负载估计可在同一 ROS 域独立运行。 [负载节点](#不开网页时读取夹爪估计) · [联合复测](../../v3/B601_experiments/validation/target-web.md#非-web-上层与-mit-仲裁联合复测)

下面的隔离回归自行启动 MoveIt 和 MuJoCo，覆盖六向平移、三轴旋转、连续参考、规划失败与网页混合点动。

```bash
./scripts/build.sh
source scripts/ros_env.sh && b601_source_workspace
B601_TEST_ROS_DOMAIN_ID=219 python3 scripts/test_target_arbitration.py --tcp-primitives --http-port 8916
```

回读保存在 `.verify/target-arbitration-219/tcp-primitives.json`。
0.1 mm 是平移命令下限。仿真和实机的误差均以关节反馈正解得到。 [仿真复测](../../v3/B601_experiments/validation/target-web.md#tcp-原语上层入口复测) · [实机复测](../../v3/B601_experiments/validation/target-web.md#tcp-平移与旋转实机复测)

#### TCP 原地旋转

`rotate_x`、`rotate_y`、`rotate_z` 后跟带符号的角度（度）。转轴过 `end_link` 的 TCP，方向与对应的 `base_link` 轴平行。正角遵循右手定则，旋转目标的 XYZ 沿用该段参考位置。角度按 360° 取带符号余量，余量为零的命令会被拒绝。

在已启动的隔离 MuJoCo MIT 和 MoveIt 会话中，可先预览，再执行平移与旋转组合。

```bash
ros2 run b601_demos tcp_primitives rotate_x 5 rotate_y -5 rotate_z 5
ros2 run b601_demos tcp_primitives --execute rotate_z 5 forward 8 rotate_z -5
```

CLI 回读 TCP 的 XYZ、四元数和姿态误差。工具旋转后，后续平移沿用旋转后的工具姿态。

### 网页 TCP 点动

使用外部高斯重力与夹爪负载估计时，从 [一键启动入口](#外部-api-一键启动) 打开网页，连接后端并授予网页控制权。在「TCP 点动」填写位移后点击方向键，或在「原地旋转」填写角度后点击 `绕 +X`、`绕 −X` 等按钮。面板上的方向和轴都以 `base_link` 为准。

同一会话连续点动时，平移在上一条已采纳的 TCP 目标上累加选中轴并保持姿态，旋转保持上一目标 XYZ 并更新姿态。首次点动、换会话或普通关节目标后的首次点动，以实测 TCP 位姿初始化。MoveIt 从最新实测关节位置规划，夹爪目标沿用该步起点的开度。网页显示反馈正解得到的 ΔXYZ，旋转另显示姿态误差。

通过网页连接 MuJoCo 或实机时，托管启动会带上用于规划的 MoveIt。
若网页附着到独立启动的后端，点动使用同一 ROS 域内的 MoveIt，可用
`ros2 launch b601_moveit_config move_group.launch.py hardware:=mujoco use_rviz:=false allow_trajectory_execution:=false`
启动 MuJoCo 模型对应的规划服务。面板显示服务是否就绪。

#### 程序调用 TCP 原语

HTTP 客户端通过 `/api/select` 获取 `session_id` 和公开的 `session`，执行期间向 `/api/heartbeat` 发送 `session_id`。向 `POST /api/tcp_jog` 发送两种会话标识、起始 `sequence` 和原语参数。平移用 `direction` 和 `distance_mm`，旋转用 `rotate_x`、`rotate_y` 或 `rotate_z` 作为 `direction`，角度字段为 `angle_deg`。下一次使用成功响应中的 `sequence + 1`。响应包含转发编号、目标与实测 XYZ、`xyzw` 顺序的四元数及 `angular_error_deg`。完成后通过 `/api/release` 释放会话。

Python ROS 2 客户端可以复用 `b601_demos.tcp_motion.TcpPlanner`。按 `primitive()` 校验原语，调用 `plan()` 得到轨迹，再由 `targets()` 生成带时间间隔的七关节采样点。`TargetClient.set_joints()` 和 `TargetClient.publish()` 均可提交这些点。原生 ROS 2 客户端按同一轨迹通过 `/b601_target_arbiter/set_target` 服务或 `/b601_target_arbiter/target` 话题提交 `TargetFrame`，并维持会话与递增序号。SDK 和 ROS 2 的仲裁入口接收关节采样点，原语名由规划层解析。 [ROS 2 接口](#ros-2-接口) · [上层验收](../../v3/B601_experiments/validation/target-web.md#tcp-原语上层入口复测)

### 点动复测记录

从工作树运行下面的命令启动控制台。连接后端和点动仍由网页操作。

```bash
ROS_DOMAIN_ID=217 ROS_LOCALHOST_ONLY=1 ./scripts/start_target_web.sh port:=8876
```

网页按重力补偿、控制权、TCP 点动与日志、关节指令的顺序排列。TCP 区域的「操作与反馈日志」可展开查看本次文件，终端也会打印 `.verify/web-recordings/<会话>/events.jsonl` 的绝对路径。记录包括网页请求与响应、TCP 点动前后显示的目标、带时间戳的关节位置与速度/力矩、仲裁目标和控制器采纳回执。完成的点动保存 `goal_xyz_mm`、`measured_xyz_mm`、`terminal_error_mm` 和 `terminal_squared_error_mm2`。最大值取各次 `terminal_error_mm` 的最大，MSE 取各次 `terminal_squared_error_mm2` 的平均。

普通启动自动创建会话目录，外部 API 一键启动将 JSONL 和 ROS 日志放在同一会话目录。两种入口都用 `B601_WEB_LOG_ROOT` 指定日志根目录。直接设置 `B601_WEB_RECORD_DIR` 时，网页使用指定目录作为本次会话目录。

网页每次连接实机，还会在同一会话目录写 `dm-feedback-*.csv`，沿用驱动的 200 Hz 记录配置，保存原始电机反馈和下发参考。通过网页归中和 Disable 后关闭控制台，便于完整保留尾部数据。外部启动的驱动仍可用 `dm_log_csv:=<绝对路径>` 指定硬件 CSV。

### 外部重力与摩擦前馈

`gravity_ff` 和 `friction_ff` 各自接受按关节名索引的最终补偿量，手臂用 N·m，主动夹爪用 N。每个关节分别选择外部重力、摩擦或对应的内部项，再加 `tff`。显式传 `0.0` 会把该项设为零。位置帧中的 `gravity_ff` 可显式更新所列关节的外部重力。各轴按自己的最近样本判定时效，使用现有的 `safety.feedback_timeout_sec`（默认 0.3 秒）。摩擦覆盖与 `tff` 仍使用 `task_torque_timeout_sec`（默认 0.5 秒），新帧省略摩擦时回到内部摩擦。缩放与偏置作用于内部项。

SDK 的 `TargetClient.set_joints()` 和 `publish()` 都接受 `gravity_ff={...}`、`friction_ff={...}`。HTTP `POST /api/target` 同样接收两个可选的关节字典。原生 ROS 2 使用 `MitTargetFrame.command` 的 `target`（`JointState`）和两个 `JointFeedforward[]` 字段。每个 `JointFeedforward` 条目包含 `joint` 和 `effort`。

同级目录 `gravity_identification/` 的传统模型返回 J2–J5 的完整保持力矩。当前共享神经网络的 `predict()` 返回 `FULL_JOINTS` 顺序的七路完整保持量，包含 URDF 标称项、负载项及 J2–J5 的学习修正。`predict_compensation()` 只返回学习修正与偏置。传入 `gravity_ff` 时应使用完整保持量。只想覆盖经过辨识的关节时，只发送 J2–J5，其余关节沿用内部计算。动态摩擦由外部模型按速度求出，再传入对应的 `friction_ff`。

```python
from gravity_basis import INPUT_JOINTS, OUTPUT_JOINTS

# model 是已加载的传统模型，client 已取得整机会话。
q = [measured_positions[name] for name in INPUT_JOINTS]
gravity_ff = dict(zip(OUTPUT_JOINTS, model.predict(q)[0].tolist()))
dispatch_id = client.set_joints(positions, 3.0, gravity_ff=gravity_ff)
```

`/b601_mit_arm/ff` 和 `/b601_mit_gripper/ff` 按摩擦、重力、任务三段回读实际采用的值。任务段包含外部任务前馈和控制器积分附加力矩。两条原生 ROS 2 旧入口 `/target` 与 `/set_target` 仍支持位置、速度和任务前馈。

各控制器的 `~/compensation_sources` 按关节回读实际选用的来源。HTTP `/api/state` 的 `compensation_sources` 提供 `gravity` 和 `friction` 两个关节字典。重力状态可为 `disabled`、`internal` 或 `external`，摩擦状态可为 `internal` 或 `external`。等待可用回读时返回 `null`。

#### 在上层启动时选择重力来源

MIT 控制器的 `use_gravity` 是重力补偿总开关。关闭时每轴重力前馈都是零。开启时各轴优先采用有效的外部值，其余情况使用内部计算。MuJoCo「关闭重力与碰撞」的纯 PD 配置关闭该开关。验证外部重力模型时，从「开启重力与碰撞」场景启动。

`gravity_source:=internal` 或省略参数时，控制器初始使用内部重力。选择 `external` 时必须通过 `gravity_api` 指定可导入的 Python 工厂，格式为 `module:factory`。工厂无参，返回对象须提供 `gravity_ff(measured_positions)`，输入是七个实测关节位置的字典，输出是按关节名索引的完整保持力矩或力。API 源码目录可以通过 `PYTHONPATH` 提供。高斯 API 默认返回 J2–J5。

从实验工作区启动独立 Web。使用内置补偿时可省略 `gravity_source`。

```bash
./scripts/start_target_web.sh gravity_source:=internal
```

只启用外部重力时，令 `gravity_root` 指向 `gravity_identification` 检出目录。

```bash
gravity_root=/path/to/seeed/gravity_identification
PYTHONPATH="$gravity_root${PYTHONPATH:+:$PYTHONPATH}" \
  ./scripts/start_target_web.sh gravity_source:=external \
  gravity_api:=neural_network.feedforward:GaussianFeedforward.load
```

同时启用新版夹爪负载估计时，令 `load_root` 指向 `load_identification` 检出目录。

```bash
gravity_root=/path/to/seeed/gravity_identification
load_root=/path/to/seeed/load_identification
PYTHONPATH="$gravity_root${PYTHONPATH:+:$PYTHONPATH}" B601_LOAD_ROOT="$load_root" \
  ./scripts/start_target_web.sh gravity_source:=external \
  gravity_api:=neural_network.feedforward:GaussianFeedforward.load \
  load_positions:=gripper load_api:=b601_load_id.gripper_load_api:create_provider
```

独立控制台启动网页和模型预览。后端连接且收到完整实测反馈后，启动时选择的外部补偿随首个有效样本生效。网页可点「使用内部重力」或「使用外部重力」手动切换。若希望先用内部、再从页面切外部，启动时同时给 `gravity_source:=internal` 和 `gravity_api:=module:factory`。切换只更新重力前馈。

| 入口 | 启动选项 |
|---|---|
| 独立 Web | `gravity_source`、`gravity_api` |
| `bringup.launch.py` 中启用的 Web | `target_web_gravity_source`、`target_web_gravity_api` |
| `bringup.launch.py` 中的 MIT 归中 | `mit_recenter_gravity_source`、`mit_recenter_gravity_api` |
| `scripts/start_mit_gravity.sh` 中的 MIT 归中 | 环境变量 `MIT_RECENTER_GRAVITY_SOURCE`、`MIT_RECENTER_GRAVITY_API` |
| 自有 Python ROS 2 节点 | `TargetClient(node, source, gravity_source="external", gravity_api="module:factory")`，或为该节点设置 ROS 参数 `gravity_source`、`gravity_api` |
| 手动 ROS 2 发令工具 `scripts/dm_mit_move.py` | `--gravity-source external --gravity-api module:factory` |
| TCP 原语命令 `tcp_primitives` | `--execute --gravity-source external --gravity-api module:factory` |
| MIT 定时轨迹执行器 `mit_trajectory` | ROS 参数 `gravity_source`、`gravity_api` |

Web、SDK、手动 CLI 和归中共用重力来源选择。默认使用内部重力。显式选择外部后，提供者按实测姿态持续更新，控制器使用各轴的新鲜外部值。停更后各轴回到内部，外部流恢复后自动采用新值。手动选内部会清除当前外部选择。手动 CLI 退出会停止它的更新，随后回到内部。

- Web 的 `POST /api/gravity_source` 接收 `{"source":"internal"}` 或 `{"source":"external"}`。网页使用启动时配置的工厂。
- SDK 可调用 `client.set_gravity_source("internal")` 或 `client.set_gravity_source("external", "module:factory")`。请求在该节点继续处理 ROS 回调时生效。
- ROS 2 服务 `/b601_target_bridge/set_gravity_source` 接收 `b601_target_interfaces/srv/SetGravitySource`。空 `efforts` 选择内部，带外部力矩时选择外部，选中提供者可通过 `/b601_target_bridge/gravity_update` 更新。选择时省略的轴使用内部模型。既有目标帧也可用 `gravity_ff` 为所列轴提供一次外部样本。
- 用 `/api/state` 的 `gravity_selection.selected` 看用户选择，`stale` 看是否停更，用 `compensation_sources.gravity` 核对逐轴实际采用的来源，取值为 `disabled`、`internal` 或 `external`。

#### 外部 API 一键启动

在已构建的实验工作区运行以下命令。

```bash
./scripts/start_target_web_external.sh
```

网页先进入预览。连接「实机」后，默认使用 Seeed 官方碰撞网格、MIT 高刚度、外部高斯重力和夹爪负载辨识。切换到 MuJoCo 时，选择「开启重力与碰撞」以启用重力补偿。 [本地控制台](http://127.0.0.1:8765/)

实机需开启软硬刚度切换时，用 `./scripts/start_target_web_external.sh mit_stiffness_switching:=true`。结束时先执行「一键归中」，核对实测到位后再点 Disable。 [双 API 实机复测](../../v3/B601_experiments/validation/target-web.md#j2-正向回读边界)

脚本默认使用本地 ROS 域 `226`，预设 `GaussianFeedforward.load` 和新版夹爪负载 API。分开存放两个辨识项目时，可通过 `B601_GRAVITY_ROOT` 和 `B601_LOAD_ROOT` 指定路径。可传 `port:=8766` 改用其他端口。

会话目录位于 `.verify/web-recordings/`，可用 `B601_WEB_LOG_ROOT` 改变根目录。终端和 `/api/state` 的 `recording_path` 显示 JSONL 路径。同配置复用已运行的预览时，继续写入该会话的日志。

| 输出 | 内容 |
|---|---|
| `events.jsonl` | 网页操作、目标转发与采纳、带时间戳的关节反馈、夹爪估计、各轴补偿来源 |
| `ros/` | Web 和后端的 ROS 启动与运行日志 |
| `dm-feedback-*.csv` | 从页面连接实机时，驱动记录的电机反馈与下发参考 |

### 客户端示例

下面的调用可在上述 MuJoCo 预览的第二个终端运行。默认预览使用 `ROS_DOMAIN_ID=227`。
会话在约 0.5 秒内需要持续收到心跳或新目标，建议心跳间隔 0.1 秒。CLI 调用若分开手动输入，
间隔可能超时，下面示例从程序取得令牌并用 SDK 定时续期。相同服务也可用任意 ROS 2 客户端调用。

```bash
source scripts/ros_env.sh && b601_source_workspace
export ROS_DOMAIN_ID=227 ROS_LOCALHOST_ONLY=1

python3 - <<'PYTHON'
import rclpy
from b601_demos.target_client import TargetClient

rclpy.init()
node = rclpy.create_node("external_target_example")
client = TargetClient(node, "external")
try:
    client.select(timeout=3.0)
    target = dict(zip(client.joints, [0.04, -0.3, -0.6, 0.03, 0.0, 0.0, 0.015]))
    print(client.set_joints(target, timeout=3.0))
    for _ in range(60):
        rclpy.spin_once(node, timeout_sec=0.02)
finally:
    client.close(timeout=3.0)
    node.destroy_node()
    rclpy.try_shutdown()
PYTHON

ros2 topic echo /b601_target_arbiter/status --qos-durability transient_local --once
```

流式策略用 `TargetClient(node, "policy")` 申请控制权，按策略频率调用
`client.publish(JointState(name=[...], position=[...], velocity=[...], effort=[...]))`，并保持节点的 ROS executor
运行以发送定时心跳。ROS 2 原生客户端可订阅状态，调用 `select_source`，
发布带私有会话号和递增序号的 `TargetFrame`，也可用 `set_target` 取得转发编号。
`select_source` 的状态公开编号可与 `revoke_source` 一起使用。

按 `tools.target_arbitration.authority_timeout_sec=0.5`，当前来源失联或仲裁链路断流时，
转发节点把新鲜的实测位置作为普通目标送入 MIT 控制器。控制器按主线的目标斜坡和刚度策略执行。
恢复发送前需重新申请，先前会话的目标即使迟到也会被拒绝。
完成任务后主动释放时，控制器继续执行已接受的目标。关闭还持有控制权的网页会触发断流持位。
转发节点通过各组的 `target_holding` 和 `target_applied` 报告状态。断流持位依赖转发进程、
ROS 通信和新鲜反馈。使用主线自带的刚度切换时，持位目标仍可按正常策略进入低刚度。

### HTTP 与命令行

本地网页可逐关节填写速度和任务前馈。HTTP `POST /api/target` 接收以下 JSON，
`session_id` 由 `POST /api/select` 返回。未列出的速度和任务前馈取零。

```json
{
  "session_id": "<session_id>",
  "sequence": 1,
  "positions": {
    "joint1": 0.04, "joint2": -0.3, "joint3": -0.6, "joint4": 0.03,
    "joint5": 0.0, "joint6": 0.0, "finger_left": 0.015
  },
  "velocities": {"joint1": 0.01},
  "tff": {"joint1": 0.25, "finger_left": 0.1}
}
```

在 MuJoCo 中用命令行发同类目标：

```bash
python3 scripts/dm_mit_move.py --set 'joint1=0.04,finger_left=0.015' \
  --vel 'joint1=0.01' --tff 'joint1=0.25,finger_left=0.1'
```

### 复测

```bash
source scripts/ros_env.sh && b601_source_workspace
python3 scripts/test_target_arbitration.py --http-port 8876
python3 scripts/test_target_arbitration.py --physical --http-port 8876
```

这个脚本会自动启动和关闭隔离 MuJoCo，验证转发节点的唯一输出、整机独占会话、七关节目标、
单关节和多关节编辑后的完整下发、控制器采纳回执、旧会话拒绝、策略流、归中交接、撤销、来源失联持位以及仲裁进程断流后的重新接管。
日志存于 `.verify/target-arbitration-227/`。完成网页预览后再运行自动验收，
或用 `B601_TEST_ROS_DOMAIN_ID` 选另一空闲 ROS 域。

## MuJoCo 抓取技能复用试验

本试验使用同级 `llm_memory` 仓库的 SQLite 技能库，在 B601 物理模型中抓取方块、圆柱和长方块。可以对比不同的姿态选择方式，并检查物体移位后的复用结果。 [操作与结果](../../v3/B601_experiments/validation/llm-memory-grasp.md)

## 文档与运行产物

仓库保留本使用说明、发布记录与可复测的验收入口。设计、试验日志和历史原始回读在本地维护。
构建和网页日志默认位于 `ros2_ws/log/`，回归输出位于 `.verify/`。旧版原始验收文件可由相应 Git 标签读取。

## 许可证

框架原创代码及文档以 MIT 许可证发布。见 [MIT 许可证](LICENSE)。

- 随包提供的 Seeed B601-DM 官方 URDF 和 STL 使用上游声明的 Apache-2.0。见 [模型来源与许可](ros2_ws/src/b601_description/assets/b601_dm/README.md)。
- 网页使用的 three.js 及其控件和加载器按 MIT 许可分发。见 [three.js 原版权声明与许可证](ros2_ws/src/b601_demos/web/vendor/THREE-LICENSE.txt)。

v3 的持稳和撤爪专项验收、在线观测审计见 [任务验收](docs/framework.md#v3-任务验收)。运行入口在相邻 Frame 的 tests/task-level-judgment/three_way.py。
