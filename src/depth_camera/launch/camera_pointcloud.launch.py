import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # RealSense 기본 런치 파일 위치
    realsense_launch_dir = os.path.join(get_package_share_directory('realsense2_camera'), 'launch')
    
    # 1. 카메라 구동 노드
    realsense_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(realsense_launch_dir, 'rs_launch.py')),
        launch_arguments={
            'align_depth.enable': 'true',
            'depth_module.depth_profile': '640x480x15',
            'rgb_camera.color_profile': '640x480x15',
            'enable_gyro': 'true',
            'enable_accel': 'true',
            'unite_imu_method': '2',
            'pointcloud.enable': 'false' 
        }.items()
    )

    # 2. 포인트클라우드 변환 노드
    pointcloud_node = Node(
        package='depth_image_proc',
        executable='point_cloud_xyzrgb_node',
        name='point_cloud_xyzrgb_node',
        remappings=[
            ('rgb/camera_info', '/camera/camera/color/camera_info'),
            ('rgb/image_rect_color', '/camera/camera/color/image_raw'),
            ('depth_registered/image_rect', '/camera/camera/aligned_depth_to_color/image_raw'),
            ('points', '/camera/camera/depth/color/points')
        ]
    )

    return LaunchDescription([
        realsense_node,
        pointcloud_node
    ])
