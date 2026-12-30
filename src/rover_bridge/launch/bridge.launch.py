from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Arduino Mega serial device'),
        DeclareLaunchArgument(
            'baud_rate', default_value='115200',
            description='Serial baud rate'),
        DeclareLaunchArgument(
            'wheel_track_m', default_value='1.0',
            description='Left-right wheel track T [m]'),
        DeclareLaunchArgument(
            'wheel_base_m', default_value='1.1',
            description='Front-rear steering axle distance L [m]'),
        DeclareLaunchArgument(
            'max_rpm', default_value='20.0',
            description='Maximum drive motor target RPM'),
        DeclareLaunchArgument(
            'steer_limit_deg', default_value='47.73',
            description='Maximum steering angle used by normal Ackermann mode [deg]'),

        Node(
            package='rover_bridge',
            executable='serial_bridge',
            name='rover_serial_bridge',
            output='screen',
            parameters=[{
                'serial_port': serial_port,
                'baud_rate': ParameterValue(baud_rate, value_type=int),
                'wheel_track_m': ParameterValue(wheel_track_m, value_type=float),
                'wheel_base_m': ParameterValue(wheel_base_m, value_type=float),
                'max_rpm': ParameterValue(max_rpm, value_type=float),
                'steer_limit_deg': ParameterValue(steer_limit_deg, value_type=float),
            }],
        ),
    ])
