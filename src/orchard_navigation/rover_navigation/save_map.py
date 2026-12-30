import argparse
from pathlib import Path
import re
import subprocess
import sys
import time
import yaml
import rclpy
from rclpy.node import Node
from slam_toolbox.srv import SerializePoseGraph


def main():
    parser=argparse.ArgumentParser(description='Save occupancy map and optional SLAM graph')
    parser.add_argument('name');parser.add_argument('--directory',default='~/ros2_ws/maps')
    parser.add_argument('--grid-only',action='store_true',help='Skip graph when using map_server/AMCL')
    args=parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]+',args.name):parser.error('Use letters, digits, underscore or dash')
    folder=Path(args.directory).expanduser();folder.mkdir(parents=True,exist_ok=True)
    target=folder/args.name
    if any(folder.glob(args.name+'.*')) or any(folder.glob(args.name+'_graph.*')):
        parser.error('Files already exist. Choose a new name to preserve previous maps.')
    result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(target),
                           '--ros-args','-p','save_map_timeout:=30.0','-p','map_subscribe_transient_local:=true'])
    if result.returncode:sys.exit(result.returncode)
    config=target.with_suffix('.yaml')
    if not config.is_file():sys.exit('Map saver returned without a YAML file')
    info=yaml.safe_load(config.read_text());image=Path(info['image'])
    if not image.is_absolute():image=folder/image
    if not image.is_file() or image.stat().st_size==0:sys.exit('Map image missing or empty')
    print('Grid saved:',config)
    if args.grid_only:return
    rclpy.init();node=Node('orchard_save_map')
    try:
        client=node.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map')
        if not client.wait_for_service(timeout_sec=5.0):sys.exit('Grid saved; graph service unavailable. Keep mapping running.')
        request=SerializePoseGraph.Request();request.filename=str(target)+'_graph'
        future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=30.0)
        if not future.done() or future.exception() is not None:sys.exit('Grid saved; graph service failed or timed out')
        response=future.result()
        if response.result != 0:sys.exit('Grid saved; graph serialization result='+str(response.result))
        outputs=[Path(str(target)+'_graph'+suffix) for suffix in ('.data','.posegraph')]
        if not all(p.is_file() and p.stat().st_size>0 for p in outputs):sys.exit('Grid saved; graph files not found')
        print('Graph saved:',*outputs)
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
