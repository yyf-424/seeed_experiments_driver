# 任务级执行数据流

Harness 将原目标、当前观测与已验收断点转成动作、阶段和验收要求。B601 执行层编译各段并采集现场证据。Judge 给出 `advance`、`adjust` 或 `harness`，计算局部微动并决定复测或交接。B601 将微动转换为关节参考并回传观测。无法局部修正时，Harness 评估是否续做或请求物理回搬。Memory 依据阶段证据和 Harness 提交的整单验收回执，筛选 LLM 动作经验并写入任务记忆。 [接口与执行说明](framework.md)

## MIT 归中控制权

[空爪停放](../../../v3/B601_experiments/docs/changes/2026-12-13-04-empty-parking.md) 从六轴归中到夹爪闭合都使用同一个 recenter 会话。夹爪指令沿用上一条六轴目标，复核成功且释放控制权后再以最后的调度号通知停机流程。现场决定是否具备空爪条件。

## v3 现场接近的控制边界

[轨迹执行器](../ros2_ws/src/b601_demos/b601_demos/mit_trajectory.py)公布目标、实测和相对时间。应用通过 Frame 发送唯一轨迹。Harness 用关节 FK 复核进度，发现异常请求取消并等待终态。执行器到位、任务夹持、收工归中和硬件失能分别留证。具体见[终态与停机记录](../../../v3/frame/docs/v3-live-handoff.md)。
