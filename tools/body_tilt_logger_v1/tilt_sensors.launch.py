from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    camera=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('realsense2_camera'))/'launch/rs_launch.py')),
        launch_arguments={
            'camera_namespace':'camera','camera_name':'camera',
            'enable_color':'true','enable_depth':'true',
            'rgb_camera.color_profile':'640x480x15','depth_module.depth_profile':'640x480x15',
            'pointcloud.enable':'false','align_depth.enable':'false',
            'enable_infra1':'false','enable_infra2':'false',
            'enable_gyro':'true','enable_accel':'true','unite_imu_method':'2',
            'publish_tf':'true',
        }.items())
    mount=Node(package='tf2_ros',executable='static_transform_publisher',name='tilt_camera_mount',
        arguments=['--x','0.45','--y','0','--z','0.50','--roll','0','--pitch','0','--yaw','0',
                   '--frame-id','base_link','--child-frame-id','camera_link'])
    imu=Node(package='imu_filter_madgwick',executable='imu_filter_madgwick_node',
        name='d435i_imu_filter',output='screen',
        parameters=[{'use_mag':False,'world_frame':'enu','publish_tf':False}],
        remappings=[('imu/data_raw','/camera/camera/imu'),('imu/data','/d435i/imu_filtered')])
    return LaunchDescription([camera,mount,imu])
