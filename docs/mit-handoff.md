# v3 真机 MIT 启动与控制交接

[v3 实机任务入口与验收](../../../v3/frame/docs/v3-task-start.md)　启动前明确任务结果，按最新观测交接。仅底层控制检查 target 跟踪精度。

[12 月 16 日 16:22 收工记录](../../../v3/frame/docs/experiments/reports/2026-12-16-vision-live.md)覆盖冷启动和正常归中失能，未验证中断后悬空接管。新会话按本次反馈核实控制权，旧记录不构成使能授权。

[启动脚本](../scripts/start_mit_gravity.sh)使用现有 ROS 2 Humble 软件栈。控制器、驱动、命令仲裁和安全监控由同一个用户级临时服务启动。Frame、视觉、MoveIt 和 Harness 保持独立。真机使能、运动与故障恢复继续遵守[现场约定](../../seeed/AGENTS.md)。[首次实机记录](../../../v3/frame/docs/experiments/reports/2026-12-15-hold-225415-4q2P.md)覆盖冷启动、保持和归中失能，未验证已使能接管。

## 启动方式

沿用当次 ROS 域和 DDS 配置，未指定域时为 211，默认只用本机。保持原来的单写入者要求。先检查原控制链、串口持有者和现场，任务端重新连接不需要再次启动底层。启用实机时使用固定高刚度 MIT、内部重力补偿和原安全监控。

| 现场目的 | 已获相应授权后使用的入口 | 实际行为 |
|---|---|---|
| 只读检查 | `scripts/start_mit_gravity.sh --read-only` | 前台只读，验证反馈及模式，无电机使能、运动帧或自动归中。关闭只读入口后再交接串口 |
| 已确认失能、允许启动归中 | `scripts/start_mit_gravity.sh` | 提交临时服务，保留原启动归中和闭空爪配置 |
| 中断后原写入者已退出，现场确认允许恢复控制 | `scripts/start_mit_gravity.sh --recover` | 提交临时服务，关闭启动归中，按当前关节接管。启用归中服务供后续明确调用 |

**两种实机入口都可使能。** 参数控制归中意图，驱动根据七路实测判断是否需要使能。普通入口仍会请求启动归中，悬空恢复请使用 `--recover`。沿用本机分段空爪收工时，启动前按当次配置设置 `MIT_STAGED_EMPTY_PARK=true` 并核对 MoveIt 碰撞检查。脚本现显式传入 `mit_recenter_check_collisions:=true`，归中需要同域 MoveIt 服务可用。重力 API 留空时省略该参数。本轮启动前独立检查了归中路径，启动归中节点内部检查当时未开启。收工前已在归中节点启用并核实。[23:47 实机启动](../../../v3/frame/docs/experiments/reports/2026-12-15-task-live-234321.md)已核实碰撞检查、分段归中和内部重力补偿开启。异常悬空接管未测。启动脚本不会自动触发收工或恢复任务。

- 服务名为 `b601-v3-mit.service`。终端退出和任务脚本结束不负责关闭服务。用户级 systemd 不可用时脚本报告失败，不回落到前台真机进程。直接执行 `ros2 launch` 不提供进程托管。用户会话结束、系统关机和服务异常退出仍可能中断控制。
- 用 `systemctl --user status b601-v3-mit.service` 和 `journalctl --user -u b601-v3-mit.service` 查启动、进程 PID、退出码和首帧提交。服务提交成功只说明命令已启动。还要核实手臂、夹爪控制器均为 active，实际关节与安全状态持续更新，首组保持帧提交成功，若要求归中还要有实测到位结果。日志不能证明每台电机都执行了命令，也不能保证查到信号发送者。
- 正常空爪收工沿用同域 `scripts/dm_park.sh --mit`，依次核对归中、硬件失能、七路独立状态和串口释放。单看进程退出、探针能通信或脚本返回码不能证明失能。控制器管理器退出后同一 launch 内的其余节点会收尾。不要以停止服务替代归中失能。急停和过温按原规程优先处理。
- 控制进程异常退出后服务不会自动重启。若用户服务或控制器启动失败，尤其是接管过程中，仍应按可能使能处理，现场核实状态。不要重放历史目标、速度或预紧。

## 首帧如何产生

1. [驱动](../ros2_ws/src/b601_hardware/src/dm_system.cpp)检查六个关节和主动指。全 0 走冷启动，全 1 跳过模式切换与重复使能，仍读回验证 MIT 模式。镜像指不计入。首帧前出现混合、故障、缺失、反馈身份错误或无效反馈时停止接管并报告，不统一使能、不下发运动帧、不擅自失能。过温和急停优先。
2. [启动文件](../ros2_ws/src/b601_bringup/launch/bringup.launch.py)先启动关节反馈，再成组激活手臂和夹爪。[控制器](../ros2_ws/src/b601_mit_controller/src/b601_mit_controller.cpp)激活时从实测姿态建立位置参考，目标速度为零，以同一内部模型生成重力补偿，写入配置增益。新目标到达前按原保持逻辑更新。
3. 驱动等待整组有效保持命令。等待时不发送初始化零帧。冷启动在完成整组检查后调用一次使能，随即进入同一写周期。接管不重复使能。首组发送失败会报告失败，已提交的单轴帧无法撤回。完整 B601 配置需要同时加载手臂与夹爪，只有一组就绪将继续等待。
4. 等待期间没有第二个控制器补发命令。原输出维持多久取决于设备实际状态，SDK 反馈不带逐帧时间戳，无法仅凭缓存识别静默陈旧数据。新模型首帧也可能与中断前的总力矩不同。离线测试不能证明真实机械臂接管时无位移。

## 离线复测

在 v3 的 B601_experiments 工作树中，先完成相关包的常规构建，再执行以下测试。测试使用替代电机 ABI 和真实控制器库，未链接厂商电机传输库。启动测试截获两个外部命令，不启动实机。

```bash
source scripts/ros_env.sh && b601_source_workspace
cmake -S tests/mit_handoff -B ros2_ws/build/offline_handoff
cmake --build ros2_ws/build/offline_handoff -j2
ctest --test-dir ros2_ws/build/offline_handoff --output-on-failure
python3 scripts/test_safety.py
python3 scripts/test_mit_recenter.py
```

[当次离线结果](../../../v3/frame/docs/experiments/reports/2026-12-15-mit-handoff.md)单列真实装置尚未验证的项目。

[轨迹衔接离线验证](../../../v3/frame/docs/experiments/reports/2026-12-15-trajectory-join.md)随 CTest 的 `mit_trajectory_join` 运行，比较 8 组整段、拆段、单点和夹爪输入。使用当前 v3 的 Python 轨迹服务采样逻辑、已构建的控制器和模拟电机接口。
