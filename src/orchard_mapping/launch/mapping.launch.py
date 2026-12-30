from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def truth(value):
    if value.lower() not in ('true', 'false'):
        raise ValueError('Boolean launch arguments must be true or false')
    return value.lower() == 'true'

def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    upstream = Path(get_package_share_directory('slam_toolbox'))
    sim = truth(value('use_sim_time'))
    ekf_enabled = truth(value('use_ekf'))
    with (upstream / 'config/mapper_params_online_async.yaml').open() as f:
        slam = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
    with Path(value('slam_config')).open() as f:
        slam.update(yaml.safe_load(f)['slam_toolbox']['ros__parameters'])
    slam.update(use_sim_time=sim, odom_frame=value('odom_frame'),
                base_frame=value('base_frame'), map_frame=value('map_frame'),
                scan_topic=value('scan_topic'), mode='mapping')
    # ParameterFile owns and cleans up a temporary ROS parameter file.
    # The stock launch performs Humble's lifecycle configure/activate sequence.
    import tempfile
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({'slam_toolbox': {'ros__parameters': slam}}, f)
        params_path = f.name
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnShutdown
    def cleanup(event, context):
        Path(params_path).unlink(missing_ok=True)
        return []
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=cleanup))]
    if ekf_enabled:
        with Path(value('ekf_config')).open() as f:
            ekf = yaml.safe_load(f)['ekf_local']['ros__parameters']
        ekf.update(use_sim_time=sim, map_frame=value('map_frame'),
                   odom_frame=value('odom_frame'), base_link_frame=value('base_frame'),
                   world_frame=value('odom_frame'), odom0=value('odom_topic'))
        if truth(value('use_imu')):
            ekf['imu0'] = value('imu_topic')
        else:
            ekf = {k: v for k, v in ekf.items() if not k.startswith('imu0')}
        actions.append(Node(package='robot_localization', executable='ekf_node',
                            name='ekf_local', output='screen', parameters=[ekf]))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(upstream / 'launch/online_async_launch.py')),
        launch_arguments={'use_sim_time': str(sim).lower(),
                          'slam_params_file': params_path}.items()))
    return actions

def generate_launch_description():
    own = Path(get_package_share_directory('orchard_mapping'))
    defaults = {'use_sim_time': 'false', 'use_ekf': 'true', 'use_imu': 'true',
                'scan_topic': '/scan', 'odom_topic': '/wheel/odom',
                'imu_topic': '/camera/camera/imu', 'map_frame': 'map',
                'odom_frame': 'odom', 'base_frame': 'base_link',
                'slam_config': str(own / 'config/slam.yaml'),
                'ekf_config': str(own / 'config/ekf.yaml')}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v)
                              for k, v in defaults.items()] + [OpaqueFunction(function=setup)])
