#!/usr/bin/env bash
set -eo pipefail

# 修改这里的启动参数。发目标、查看状态和停机的终端须使用同一 ROS_DOMAIN_ID。
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-211}
ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
HARDWARE=dm                     # dm 或 mujoco。重力补偿支持这两个后端。
DM_COMMAND_MODE=mit_impedance
MIT_GRAVITY_COMPENSATION=true
MIT_STIFFNESS_SWITCHING=false  # true 开启软硬切换，false 保持高刚度，auto 沿用预设。
MIT_RECENTER_GRAVITY_SOURCE="${MIT_RECENTER_GRAVITY_SOURCE:-internal}"
MIT_RECENTER_GRAVITY_API="${MIT_RECENTER_GRAVITY_API:-}"  # external 时使用 module:factory。
DM_ENABLE_MOTORS=true          # 真机 true 会使能并自动归中。现场确认后再启动。
USE_SAFETY=true
USE_RVIZ=false

recenter=true
if (( $# > 1 )); then
  echo '用法：start_mit_gravity.sh [--recover|--read-only]' >&2
  exit 2
fi
case "${1:-}" in
  "") ;;
  --recover) recenter=false ;;
  --read-only) DM_ENABLE_MOTORS=false; recenter=false ;;
  *) echo '用法：start_mit_gravity.sh [--recover|--read-only]' >&2; exit 2 ;;
esac

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source scripts/ros_env.sh
b601_source_workspace
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

launch=("$(command -v ros2)" launch b601_bringup bringup.launch.py \
  "hardware:=$HARDWARE" \
  "dm_command_mode:=$DM_COMMAND_MODE" \
  "mit_gravity_compensation:=$MIT_GRAVITY_COMPENSATION" \
  "mit_stiffness_switching:=$MIT_STIFFNESS_SWITCHING" \
  "mit_recenter_gravity_source:=$MIT_RECENTER_GRAVITY_SOURCE" \
  "dm_enable_motors:=$DM_ENABLE_MOTORS" \
  "use_safety:=$USE_SAFETY" \
  "mit_staged_empty_park:=${MIT_STAGED_EMPTY_PARK:-false}" \
  "mit_recenter_check_collisions:=true" \
  "mit_recenter_on_startup:=$recenter" \
  "use_rviz:=$USE_RVIZ")

# Humble 的 launch CLI 拒绝 name:=，内部补偿沿用 launch 文件默认值。
if [[ -n $MIT_RECENTER_GRAVITY_API ]]; then
  launch+=("mit_recenter_gravity_api:=$MIT_RECENTER_GRAVITY_API")
fi

if [[ $HARDWARE != dm || $DM_ENABLE_MOTORS != true ]]; then
  exec "${launch[@]}"
fi

# 固定单元名与设备对应，避免按试次或 ROS 域创建多个写入进程。
# 不依赖调用方的终端、任务组或标准流，不安装常驻配置，不自动重启。
service=(systemd-run --user --unit=b601-v3-mit.service --collect --service-type=exec
  --working-directory="$PWD" --property=Restart=no
  --property=StandardOutput=journal --property=StandardError=journal)
for name in PATH PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH \
    ROS_DOMAIN_ID ROS_LOCALHOST_ONLY ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_HOME ROS_LOG_DIR \
    RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI \
    B601_RUN_LOG_DIR PYTHONUNBUFFERED; do
  if [[ -v $name ]]; then
    service+=("--setenv=$name=${!name}")
  fi
done
"${service[@]}" -- "${launch[@]}"
printf '已提交 b601-v3-mit.service，域 %s，启动归中 %s。请另核实控制器状态、首帧和反馈。\n' "$ROS_DOMAIN_ID" "$recenter"
echo '日志见 journalctl --user -u b601-v3-mit.service，正常收工沿用 dm_park.sh --mit。'
