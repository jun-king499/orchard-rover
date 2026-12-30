import argparse
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty
from orchard_rgbd.cloudio import validate_database


def main():
    p=argparse.ArgumentParser(description='Pause RTAB-Map, flush memory through backup service, verify saved .db and .db.back')
    p.add_argument('database',help='Exact database path used in bringup')
    args=p.parse_args();path=Path(args.database).expanduser().resolve()
    rclpy.init();n=Node('orchard_finish_3d_map')
    try:
        from rcl_interfaces.srv import GetParameters
        get=n.create_client(GetParameters,'/rtabmap/get_parameters')
        if not get.wait_for_service(timeout_sec=5):raise RuntimeError('RTAB-Map node not available')
        req=GetParameters.Request();req.names=['database_path']
        future=get.call_async(req);rclpy.spin_until_future_complete(n,future,timeout_sec=10)
        if not future.done() or future.exception():raise RuntimeError('Cannot verify active database path')
        active=Path(future.result().values[0].string_value).expanduser().resolve()
        if active!=path:raise ValueError('Active database is '+str(active)+', not '+str(path))
        for service in ('pause','backup'):
            client=n.create_client(Empty,'/rtabmap/'+service)
            if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Service unavailable: '+service+'; stop launch with Ctrl+C to flush normally')
            print('Calling',service,flush=True)
            started=time.time();f=client.call_async(Empty.Request())
            rclpy.spin_until_future_complete(n,f,timeout_sec=120)
            if not f.done() or f.exception():raise RuntimeError('Service failed or timed out: '+service)
            if service=='backup':
                backup=Path(str(path)+'.back')
                if not backup.is_file() or backup.stat().st_mtime<started-2:raise RuntimeError('Fresh .db.back file not found')
        count=validate_database(path);backup_count=validate_database(str(path)+'.back')
        print('Saved:',path,'mapping nodes=',count)
        print('Backup:',str(path)+'.back','mapping nodes=',backup_count)
        print('RTAB-Map is PAUSED. You may export the cloud, then stop launch with Ctrl+C.')
    finally:n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
