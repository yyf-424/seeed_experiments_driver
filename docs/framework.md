# B601 任务级执行框架

`scripts/b601_task_execution` 提供物体、夹爪和容器的物理环境，`scene/` 提供持物碰撞、偏移、方向、支撑和退离几何。`b601_execution_types.py` 统一载荷状态、运动结果及拒绝类型。

`ContainerMotion` 负责 RGB-D 与关节配对、阶段编译、控制参考下发及观测刷新。`ActionTaskTrial` 安装通过 Harness 校验的候选，记录动作、阶段和已验收目标。`PhysicalRecoveryTrial` 提供当前观测、回搬和原支撑复核给 Harness 恢复过程。Judge 持有局部修正策略，执行器将收到的微动命令转换为关节动作。Memory 记录计划、阶段、视觉帧和整单回执。

执行器向 Memory 提供已安装计划的来源、阶段回执和配对视觉证据。Harness 把独立整单验收结果及已执行动作的回执转交 Memory，由 Memory 筛选和写入两层经验。遇到记忆选项失败时，执行器在断点回传选项 ID。下一次执行以新会话开始。 [动作记忆接口](../../llm_memory/README.md#任务动作记忆)

任务级联调从 `v4/B601_experiments` 加载执行器。ROS 联调先在此工作树运行 `./scripts/build.sh`，再加载构建结果。整单 MuJoCo 仿真从项目根运行 `v2/frame/tests/task-level-judgment/run_current.py`。本工作树也提供原有的 B601 实机轨迹与控制入口。 [Frame 任务级说明](../../frame/docs/task-progress.md) · [变更记录](../../../v3/B601_experiments/docs/changes/2026-12-05-01-task-execution-ownership.md)

## MuJoCo 关节反馈噪声

容器任务仿真的六轴位置噪声从标准差 0.0075 rad 的高斯分布抽样。每个 200 Hz 关节反馈采样都对同一瞬间的无噪关节和带噪关节做正运动学。如果 `grasp_center` 的三维位置偏差超过 5 mm，就按比例缩小六轴扰动并复核，直到偏差在 5 mm 内。5 mm 是单个采样的偏差上限。Frame 的运行协议保存 `joint_position_sigma` 和 `tcp_position_noise_max_m`。

## 持物位姿复核

Judge 验收持物阶段后，执行器保存当前工件相对 TCP 的位姿和对应的 RGB-D 采集视角。观测缺失或低可信时，复核优先使用 Harness 提供的 TCP 观测路点。没有路点且末端已离开最近可信视角时，尝试回到该视角。

编译复核轨迹时使用最近可信工件位姿估算持物几何，校验关节位置、速度以及工件与已观测托盘和障碍的碰撞。闭爪目标沿用当前命令，开度和负载偏离既有夹持条件时停止继续移动并清除参考。移动后采集的 RGB-D 帧仍需与关节配对并通过位姿可信度检查。回执在 `observation_attempts[].held_pose_recheck` 记录参考采集戳和复核结果。 [设计与验收](../../../v3/B601_experiments/docs/changes/2026-12-07-01-held-pose-recheck.md)

## 阶段局部修正

Judge 首次返回 `adjust` 后，执行器调用 Judge 的 `correct_phase()`。Judge 持有 5 秒预算、半偏差步长、1 mm 下限和最终交接判决。MuJoCo 向 Judge 提供仿真时钟、运动粒度、观测刷新时长和原有的 45 mm/s 名义速度。执行器用本地关节驱动执行每条微动，回传新观测或驱动拒绝原因。

阶段回执在 `task_judgment.local_correction` 记录耗时、尝试次数和停止原因，`visual_actions` 记录测得偏差、名义步长和微动时长。 [Judge 阶段接口](../../judge/task_progress/README.md)

B601 用 RGB-D 采集时刻的关节反馈提供夹爪几何、目标点和采集戳。Judge 比较自滤前后的工件中心，并可要求 B601 持位等待新帧。B601 回传观测和 Judge 的阶段回执。Harness 接收 Judge 的诊断，整理续规划和初态重评所用的场景及断点状态。 [试验设计](../../../v3/B601_experiments/docs/changes/2026-12-06-01-pose-confidence-recheck.md)

## v3 任务验收

普通任务保留原始有序结果的验收规则。专项任务在末目标指定 completion_phase。hold 记录持稳段中每次物理步的双指接触和离开支撑情况，retreat 按实际指端是否退出盒口和判决结果复核。两者仍需满足原有独立物理目标。outcome_audit 保存基于配对观测的目标判断，独立物理验收及阶段判决分别记录。直接仿真标明 mujoco_direct，未调用 ROS Action 的成功值为空。

## v3 规划配图

`ContainerSensors` 在图像实际到达时保存最新一帧 RGB 和采集时戳。`ActionTaskTrial.planning_observation()` 使用 [planning_image.py](../scripts/b601_task_execution/planning_image.py) 为同一时戳的配对观测添加 `rgb_jpeg_base64`，不使用未来帧、旧检测缓存或 Judge 的 4×4 特征替代画面。深度仍由现有检测流程生成公制几何信息。只有到达模型调用时，Harness 才把该图像交给配置的模型。实时真机应用通过 Frame 提供的配对观测组装相同字段。

### v3 任务推进和独立计分

[ObservedProgress](../scripts/b601_task_execution/observed_progress.py) 供任务执行和历史任务基准共用。Judge 依据相机交付帧、配对关节和当前反馈判断原目标。中间目标在观测成立时记录，最后一个结果在下一张不同采集时戳的帧上复核。持稳看整个保持阶段的夹持证据，撤爪看关节投影的指尖下缘和观测盒沿。初态恢复使用当前物体位置和方向。

独立测量与动作、阶段、目标检查点分别保存。完成执行与恢复后统一计分，在线无法从成功标签决定是否返工。整单成功经验保留原有独立验收要求。见[设计记录](../../../v3/B601_experiments/docs/changes/2026-12-13-03-observed-progress.md)。

## 启动与停放

v3 启动自动归中与正常 MIT 停放复用同一个归中节点。完成六轴动作后，节点使用当前仲裁会话闭合空爪并复核实测反馈。[配置与跳过方法](../README.md#电机侧-mit-归中)
