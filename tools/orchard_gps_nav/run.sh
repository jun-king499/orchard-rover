#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=61
unset ROS_LOCALHOST_ONLY
export LC_ALL=C
cd "$(dirname "$0")"
ws="$HOME/ros2_ws"
db="$ws/maps3d/outdoor_nav_work.db"
case "${1:-}" in
snapshot)
  cfg=$(timeout 10s ros2 param get /rtabmap database_path)
  [[ "$cfg" == *": $db" ]] || { echo "야외 지도 불일치: $cfg"; exit 1; }
  python3 snapshot.py ;;
plan-nav|drive-nav)
  [[ -s grid.cdr && -s grid.sha256 ]] || { echo 'snapshot 먼저 실행'; exit 1; }
  nodes=$(timeout 10s ros2 node list)
  if grep -Eq '/(orchard_gps_primary_shadow|orchard_gps_localizer|rgbd_odometry|rtabmap|controller_server|orchard_vehicle_bridge|orchard_rtk_fusion|orchard_nav_ekf|amcl|map_server)$' <<<"$nodes"; then echo '기존 nav 또는 시험 노드 종료 필요'; exit 1; fi
  d=false; [[ "$1" != drive-nav ]] || d=true
  exec ros2 launch "$ws/tools/indoor_mapping/rtabmap_indoor/outdoor_gps_primary.launch.py" mode:=navigate planar:=true drive:="$d" use_lidar:=true use_imu:=true preview:=grid camera_profile:=424x240x15 database:="$db" arduino_port:=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 lidar_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 ;;
status) exec ros2 topic echo /orchard/gps_primary_status std_msgs/msg/String --field data ;;
plan) python3 plan.py ;;
goal)
  read -r -p '이전 목표 종료·통로·조향·지도 자세 확인. 전방 짧은 목표 준비 후 GO: ' a
  [[ "$a" == GO ]] || exit 1
  g(){ timeout 8s ros2 param get "$1" "$2"; }
  [[ "$(g /orchard_vehicle_bridge odometry_topic)" == *': /orchard/gps_odom' && "$(g /orchard_vehicle_bridge max_speed_mps)" == *': 0.05' && "$(g /orchard_vehicle_bridge tf_auto_resume)" == *': False' ]] || { echo 'GPS 브리지 입력/속도/모드 확인 실패'; exit 1; }
  [[ "$(g /controller_server FollowPath.desired_linear_vel)" == *': 0.05' ]] || { echo 'controller 속도 확인 실패'; exit 1; }
  s=$(timeout 6s ros2 topic echo /orchard/gps_primary_status std_msgs/msg/String --once --field data)
  grep -qx GPS_FIXED <<<"$s" || { echo "첫 실차 출발은 FIXED 필요: $s"; exit 1; }
  timeout 8s ros2 topic pub --once /rover_enable std_msgs/msg/Bool '{data: true}'
  exec ros2 topic echo /orchard/drive_status std_msgs/msg/String --field data --qos-reliability best_effort ;;
stop)
  timeout 8s ros2 service call /orchard/stop std_srvs/srv/Trigger '{}' || true
  timeout 8s ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}' ;;
*) echo 'snapshot | plan-nav | status | plan | drive-nav | goal | stop';exit 2 ;;
esac
