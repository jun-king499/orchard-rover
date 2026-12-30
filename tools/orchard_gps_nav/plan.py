import time,math,rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav_msgs.msg import Odometry
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped
rclpy.init();n=Node('orchard_gps_plan_only');box=[]
n.create_subscription(Odometry,'/orchard/gps_odom',lambda m:box.append(m),1)
c=ActionClient(n,ComputePathToPose,'/compute_path_to_pose')
if not c.wait_for_server(timeout_sec=12):raise SystemExit('planner 서버 없음')
# WAIT_FRESH_GPS_ODOM
end = time.monotonic() + 8
ages = []
o = None
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
    if not box:
        continue
    candidate = box[-1]
    box.clear()
    st = candidate.header.stamp
    age = (n.get_clock().now().nanoseconds -
           (st.sec * 1_000_000_000 + st.nanosec)) / 1e9
    ages.append(age)
    if -0.10 <= age < 0.65:
        o = candidate
        print(f'사용할 위치: 지연 {age:.3f}초 | 확인한 샘플 {len(ages)}개')
        break
if o is None:
    if not ages:
        raise SystemExit('8초 동안 /orchard/gps_odom 수신 0개')
    raise SystemExit(f'신선한 위치 없음: {len(ages)}개 | 지연 최소/최대 '
                     f'{min(ages):.3f}/{max(ages):.3f}초')
p=o.pose.pose;q=p.orientation;y=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
g=ComputePathToPose.Goal();g.goal.header.frame_id='map';g.goal.header.stamp=n.get_clock().now().to_msg()
g.goal.pose.position.x=p.position.x+math.cos(y);g.goal.pose.position.y=p.position.y+math.sin(y);g.goal.pose.orientation=q
g.planner_id='GridBased';g.use_start=False
def await_result(f,t):
    rclpy.spin_until_future_complete(n,f,timeout_sec=t)
    if not f.done():raise SystemExit('planner 응답 시간 초과')
    return f.result()
h=await_result(c.send_goal_async(g),8)
if not h.accepted:raise SystemExit('계획 요청 거절')
r=await_result(h.get_result_async(),20);count=len(r.result.path.poses)
print('전방 1 m 계획만 수행: action 상태',r.status,'경로 점',count)
if r.status!=4 or not count:raise SystemExit(1)
