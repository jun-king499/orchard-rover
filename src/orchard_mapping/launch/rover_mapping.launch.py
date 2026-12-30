from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

def setup(context):
    val = lambda k: LaunchConfiguration(k).perform(context)
    own = Path(get_package_share_directory('orchard_mapping'))
    if val('arduino_port') == val('lidar_port'):
        raise ValueError('Arduino and LiDAR must use different serial ports')
    with (own/'config/ydlidar_x4_pro.yaml').open() as f:
        lidar = yaml.safe_load(f)['ydlidar_ros2_driver_node']['ros__parameters']
    lidar['port'] = val('lidar_port')
    nodes = [
        Node(package='rover_bridge', executable='serial_bridge', output='screen',
             parameters=[{'serial_port': val('arduino_port'), 'baud_rate': 115200,
                          'wheel_track_m': float(val('wheel_track_m')),
                          'wheel_base_m': float(val('wheel_base_m'))}]),
        Node(package='orchard_mapping', executable='wheel_odometry.py', output='screen',
             parameters=[{'wheel_radius_m': float(val('wheel_radius_m')),
                          'wheel_track_m': float(val('wheel_track_m')),
                          'left_sign': float(val('left_sign')), 'right_sign': float(val('right_sign'))}]),
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', output='screen', parameters=[lidar]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(own/'launch/mapping.launch.py')),
             launch_arguments={'use_imu': val('use_imu'), 'imu_topic': val('imu_topic')}.items())]
    if val('publish_laser_tf').lower() == 'true':
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x',val('laser_x'),'--y',val('laser_y'),'--z',val('laser_z'),
                       '--roll',val('laser_roll'),'--pitch',val('laser_pitch'),'--yaw',val('laser_yaw'),
                       '--frame-id','base_link','--child-frame-id','laser_frame']))
    return nodes

def generate_launch_description():
    defaults = {'arduino_port':'/dev/rover_arduino', 'lidar_port':'/dev/ydlidar',
                'wheel_track_m':'1.0', 'wheel_base_m':'1.1', 'wheel_radius_m':'0.13',
                'left_sign':'1.0','right_sign':'1.0','use_imu':'false',
                'imu_topic':'/camera/camera/imu','publish_laser_tf':'false',
                'laser_x':'0.0','laser_y':'0.0','laser_z':'0.0',
                'laser_roll':'0.0','laser_pitch':'0.0','laser_yaw':'0.0'}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
