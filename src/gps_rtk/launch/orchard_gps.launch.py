"""Compatibility entry: SLAM only, GPS recording by default (no driver startup)."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    target=Path(get_package_share_directory('orchard_rtabmap'))/'launch/bringup.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('gps_mode',default_value='record'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(target)),
            launch_arguments={'gps_mode':LaunchConfiguration('gps_mode')}.items())])
