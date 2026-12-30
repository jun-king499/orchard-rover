from runtime import durable
from pathlib import Path
import hashlib,time,rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from rclpy.serialization import serialize_message
from nav_msgs.msg import OccupancyGrid
rclpy.init();n=Node('gps_nav_grid_capture');out=[]
def take(m):
    if m.header.frame_id=='map' and len(m.data)==m.info.width*m.info.height and m.info.resolution>0 and len(m.data)>100 and max(m.data)>50 and min(abs(i) for i in m.data)==0:out.append(m)
for q in (durable(),Q):n.create_subscription(OccupancyGrid,'/map',take,q)
end=time.monotonic()+12
while not out and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.25)
if not out:raise SystemExit('지도 미수신: 기존 RTAB-Map을 유지한 채 publish_map 호출 후 다시 snapshot')
m=out[0];raw=serialize_message(m);folder=Path(__file__).parent
if (folder/'grid.cdr').exists():raise SystemExit('이미 저장한 grid.cdr 있음. 새로 저장하려면 새 폴더 사용')
(folder/'grid.cdr').write_bytes(raw);(folder/'grid.sha256').write_text(hashlib.sha256(raw).hexdigest())
print('GPS 기준점과 사용할 지도 저장 완료:',m.info.width,m.info.height,m.info.resolution)
