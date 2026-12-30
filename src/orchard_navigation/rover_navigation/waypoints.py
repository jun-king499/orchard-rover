"""Sequential NavigateToPose goals; stops on the first failed goal."""
import argparse
from pathlib import Path
import math
import sys
import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool


def main():
    p=argparse.ArgumentParser()
    p.add_argument('file');p.add_argument('--execute',action='store_true')
    p.add_argument('--goal-timeout',type=float,default=180.0)
    args=p.parse_args();cfg=yaml.safe_load(Path(args.file).expanduser().read_text())
    goals=cfg.get('waypoints',[])
    if not goals:sys.exit('No waypoints')
    for g in goals:
        if not all(math.isfinite(float(g[k])) for k in ('x','y','yaw')):sys.exit('Nonfinite waypoint')
    print('Frame:',cfg.get('frame_id','map'),'Goals:',goals)
    if not args.execute:
        print('Preview only. Add --execute to send goals. This does not enable motors.')
        return
    rclpy.init();node=Node('orchard_waypoints');client=ActionClient(node,NavigateToPose,'/navigate_to_pose')
    disable=node.create_publisher(Bool,'/rover_enable',10);active=None
    def stop():
        msg=Bool();msg.data=False
        for _ in range(3):disable.publish(msg);rclpy.spin_once(node,timeout_sec=0.05)
    try:
        if not client.wait_for_server(timeout_sec=20.0):sys.exit('NavigateToPose not available')
        for i,g in enumerate(goals,1):
            goal=NavigateToPose.Goal();goal.pose.header.frame_id=cfg.get('frame_id','map')
            goal.pose.header.stamp=node.get_clock().now().to_msg()
            goal.pose.pose.position.x=float(g['x']);goal.pose.pose.position.y=float(g['y'])
            goal.pose.pose.orientation.z=math.sin(float(g['yaw'])/2);goal.pose.pose.orientation.w=math.cos(float(g['yaw'])/2)
            future=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,future,timeout_sec=10.0)
            if not future.done() or not future.result().accepted:stop();sys.exit('Goal rejected or send timed out')
            active=future.result();result=active.get_result_async()
            deadline=time.monotonic()+args.goal_timeout
            while not result.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=0.1)
            if not result.done():
                cancel=active.cancel_goal_async();rclpy.spin_until_future_complete(node,cancel,timeout_sec=3.0)
                stop();sys.exit('Goal timed out; cancellation requested and motors disabled')
            if result.result().status!=4:stop();sys.exit('Navigation failed with status '+str(result.result().status))
            print(f'Goal {i}/{len(goals)} succeeded')
        stop();print('All goals succeeded; motors disabled')
    except KeyboardInterrupt:
        stop()
        if active is not None:
            cancel=active.cancel_goal_async();rclpy.spin_until_future_complete(node,cancel,timeout_sec=2.0)
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
