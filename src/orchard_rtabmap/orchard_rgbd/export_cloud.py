import argparse
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from rtabmap_msgs.srv import PublishMap
from orchard_rgbd.cloudio import cloud_arrays,write_ply


def main():
    p=argparse.ArgumentParser(description='Request assembled global RTAB-Map cloud and save colored PLY')
    p.add_argument('output');p.add_argument('--voxel',type=float,default=0.05)
    p.add_argument('--max-points',type=int,default=300000);p.add_argument('--timeout',type=float,default=90.)
    args=p.parse_args()
    if Path(args.output).expanduser().exists():p.error('Output exists; choose a new filename')
    rclpy.init();n=Node('orchard_export_cloud');received=[]
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def receive(m):received[:]=[m]
    sub=n.create_subscription(PointCloud2,'/rtabmap/cloud_map',receive,qos)
    client=n.create_client(PublishMap,'/rtabmap/publish_map')
    try:
        if not client.wait_for_service(timeout_sec=10.):raise RuntimeError('RTAB-Map publish_map service unavailable')
        # Allow subscriber discovery before requesting the complete map.
        until=time.monotonic()+2
        while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.1)
        # Keep the retained cloud if no new cloud is published.
        req=PublishMap.Request();req.global_map=True;req.optimized=True;req.graph_only=False
        print('Requesting global colored cloud; this may take time on large maps.',flush=True)
        future=client.call_async(req)
        rclpy.spin_until_future_complete(n,future,timeout_sec=args.timeout)
        if not future.done() or future.exception():raise RuntimeError('Map publication service failed or timed out')
        until=time.monotonic()+args.timeout
        while not received and time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.1)
        if not received:raise RuntimeError('No cloud received; check RGB-D mapping nodes and /rtabmap/cloud_map publisher QoS')
        xyz,rgb=cloud_arrays(received[-1],args.voxel,args.max_points)
        output=write_ply(args.output,xyz,rgb)
        print('Saved',output,'vertices=',len(xyz),'bytes=',output.stat().st_size)
    finally:n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
