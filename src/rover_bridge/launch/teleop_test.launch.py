from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    baud_rate = LaunchConfiguration('baud_rate')
    wheel_track_m = LaunchConfiguration('wheel_track_m')
    wheel_base_m = LaunchConfiguration('wheel_base_m')
    max_rpm = LaunchConfiguration('max_rpm')
    steer_limit_deg = LaunchConfiguration('steer_limit_deg')
    linear_speed = LaunchConfiguration('linear_speed')
    steer_step = LaunchConfiguration('steer_step_deg')

    teleop_command = [
        'source /opt/ros/humble/setup.bash; '
        'source ~/ros2_ws/install/setup.bash; '
        'ros2 run rover_bridge teleop_keyboard --ros-args '
        '-p linear_speed:=', linear_speed,
        ' -p steer_step_deg:=', steer_step,
        ' -p steer_limit_deg:=', steer_limit_deg,
        '; exec bash'
    ]

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud_rate', default_value='115200'),
        DeclareLaunchArgument('wheel_track_m', default_value='1.0'),
        DeclareLaunchArgument('wheel_base_m', default_value='1.1'),
        DeclareLaunchArgument('max_rpm', default_value='20.0'),
        DeclareLaunchArgument('steer_limit_deg', default_value='47.73'),
        DeclareLaunchArgument('linear_speed', default_value='0.12'),
        DeclareLaunchArgument('steer_step_deg', default_value='2.0'),

        Node(
            package='rover_bridge',
            executable='serial_bridge',
            name='rover_serial_bridge',
            output='screen',
            parameters=[{
                'incremental_teleop': True,
                'serial_port': serial_port,
                'baud_rate': ParameterValue(baud_rate, value_type=int),
                'wheel_track_m': ParameterValue(wheel_track_m, value_type=float),
                'wheel_base_m': ParameterValue(wheel_base_m, value_type=float),
                'max_rpm': ParameterValue(max_rpm, value_type=float),
                'steer_limit_deg': ParameterValue(steer_limit_deg, value_type=float),
            }],
        ),

        ExecuteProcess(
            cmd=['gnome-terminal', '--', 'bash', '-lc', teleop_command],
            output='screen',
        ),
    ])
