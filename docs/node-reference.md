# 任务级执行入口

Python `b601_task_execution.recovery.PhysicalRecoveryTrial` 接收场景、规划源及模型权重，运行 MuJoCo 并提交物理验收。Frame 的 `/b601_frame/task/plan_task_progress` 转发原目标到 Harness。B601 的轨迹及控制器接口沿用 [运行手册](../README.md#ros-2-接口)。

容器仿真将时钟、直接驱动和新观测接到 Judge 的 `correct_phase()`，并向 Memory 的 `TaskActionEvidence` 回传阶段证据。试验参数 `--task-memory-db` 指定跨任务的两层动作记忆库。每单的 `memory.sqlite3` 记录计划、阶段和观测。 [执行框架](framework.md)

## MIT 空爪归中

`/b601_mit_recenter/park_empty` 与 `/b601_mit_recenter/recenter` 都使用 `std_srvs/srv/Trigger`。前者增加六轴到位后的闭爪和联合复核，后者仅归中六轴。客户端 `mit_recenter_call --close-empty-gripper` 选择前者。启动参数和现场确认见[操作说明](../README.md#电机侧-mit-归中)。反馈失效或超时返回失败，申请取消持位，不发布成功凭据。
