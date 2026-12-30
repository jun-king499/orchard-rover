#!/usr/bin/env bash
# Jetson / ROS 2 Humble / 야외 RViz Nav2 Goal
set -e
if [[ ! -r /opt/ros/humble/setup.bash || ! -r "$HOME/ros2_ws/install/setup.bash" ]]; then
  echo 'ROS Humble 또는 ros2_ws 설치 경로를 확인해 주세요.' >&2; exit 1
fi
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=61
unset ROS_LOCALHOST_ONLY
work="$HOME/ros2_ws"
indoor="$work/tools/indoor_mapping"
db="$work/maps3d/outdoor_nav_work.db"
arduino=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
lidar=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
case "${1:-}" in
filter)
  exec ros2 run laser_filters scan_to_scan_filter_chain --ros-args \
    --params-file "$indoor/rear_sector_40deg.yaml" -r scan:=/scan -r scan_filtered:=/scan_mapping ;;
nav)
  existing=$(timeout 12s ros2 node list) || exit 1
  if grep -Eq '/(orchard_rtk_fusion|orchard_vehicle_bridge|rgbd_odometry|orchard_nav_ekf|rtabmap)$' <<<"$existing"; then
    echo '이전 nav 또는 shadow 노드를 먼저 종료하세요.' >&2; exit 1
  fi
  for p in "$arduino" "$lidar" "$indoor/rtabmap_indoor/outdoor_rtk_v1.launch.py" "$db"; do
    [[ -e "$p" ]] || { echo "찾을 수 없음: $p"; exit 1; }
  done
  exec ros2 launch "$indoor/rtabmap_indoor/outdoor_rtk_v1.launch.py" \
    fixed_only:=true gps_mode:=off mode:=navigate planar:=true drive:=true use_lidar:=true use_imu:=true preview:=grid \
    camera_profile:=424x240x15 database:="$db" arduino_port:="$arduino" lidar_port:="$lidar" ;;
goal)
  current=$(LC_ALL=C timeout 12s ros2 param get /orchard_vehicle_bridge odometry_topic) || exit 1
  [[ "$current" == *": /orchard/rtk_odom" ]] || { echo '브리지 입력 불일치'; exit 1; }
  state=$(timeout 8s ros2 topic echo /orchard/rtk_fusion_status std_msgs/msg/String --field data --once) || exit 1
  grep -Eq '^(RGBD_ALIGNING|RGBD|RGBD_FIXED); aligned=(True|False); fixed_only=True$' <<<"$state" || { echo "Fixed 전용 모드 또는 오도메트리 확인 실패: $state"; exit 1; }
  export LC_ALL=C
  timeout 12s ros2 param set /controller_server failure_tolerance 5.0
  mode=$(timeout 12s ros2 param get /orchard_vehicle_bridge tf_auto_resume)
  [[ "$mode" == *"Boolean value is: False"* ]] || { echo "기본 모드 확인 실패: $mode"; exit 1; }
  timeout 12s ros2 param set /controller_server FollowPath.desired_linear_vel 0.10
  timeout 12s ros2 param set /velocity_smoother max_velocity '[0.10, 0.0, 0.10909090909090907]'
  linear=$(timeout 12s ros2 param get /controller_server FollowPath.desired_linear_vel)
  limits=$(timeout 12s ros2 param get /velocity_smoother max_velocity)
  echo "$mode"; echo "$linear"; echo "$limits"
  python3 - "$linear" "$limits" <<'CHECK'
import ast, math, re, sys
num=re.search(r'Double value is:\s*(\S+)',sys.argv[1])
arr=re.search(r'\[[^\]]+\]',sys.argv[2])
values=ast.literal_eval(arr.group()) if arr else []
expected=[0.10,0.,0.10909090909090907]
if not (num and math.isclose(float(num[1]),0.10) and len(values)==3
        and all(math.isclose(a,b) for a,b in zip(values,expected))):
    raise SystemExit('속도 제한을 확인하지 못해 활성화하지 않습니다.')
CHECK
  read -r -p '이전 목표 종료, 조향 정면, 위치·통로 확인 후 GO 입력: ' answer
  [[ "$answer" == GO ]] || { echo '활성화하지 않았습니다.'; exit 1; }
  ros2 topic echo /orchard/drive_status std_msgs/msg/String --field data --qos-reliability best_effort &
  mon=$!
  trap 'kill "$mon" 2>/dev/null || true' EXIT
  sleep 2
  timeout 10s ros2 topic pub --once /rover_enable std_msgs/msg/Bool '{data: true}'
  wait "$mon" ;;
stop)
  ros2 service call /orchard/stop std_srvs/srv/Trigger '{}'
  ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}' ;;
map)
  ros2 service call /rtabmap/publish_map rtabmap_msgs/srv/PublishMap '{global_map: true, optimized: true, graph_only: false}' ;;
*) echo '사용법: bash orchard_outdoor.sh {filter|nav|goal|stop|map}'; exit 2 ;;
esac
