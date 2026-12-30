"""One launch for mapping, AMCL localization, or Nav2. Humble only."""
from pathlib import Path
import math
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def merge(a, b):
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(a.get(k), dict):
            merge(a[k], v)
        else:
            a[k] = v
    return a


def setup(context):
    from launch.substitutions import LaunchConfiguration
    val = lambda k: LaunchConfiguration(k).perform(context)
    def flag(k):
        v = val(k).lower()
        if v not in ('true', 'false'):
            raise ValueError(k + ' must be true or false')
        return v == 'true'
    own = Path(share('orchard_navigation'))
    mode, source = val('mode'), val('odom_source')
    if mode not in ('mapping', 'localize', 'navigate'):
        raise ValueError('mode must be mapping, localize or navigate')
    if source not in ('rf2o', 'wheel'):
        raise ValueError('odom_source must be rf2o or wheel')
    drive, imu = flag('drive'), flag('use_imu')
    if source == 'wheel' and not drive:
        raise ValueError('wheel odometry needs drive:=true to receive Arduino telemetry; bridge starts disabled')
    if drive and val('arduino_port') == val('lidar_port'):
        raise ValueError('Arduino and LiDAR must use separate serial devices')
    load = lambda p: yaml.safe_load(Path(p).expanduser().read_text())
    robot = load(val('robot_config'))
    radius = float(robot['minimum_turning_radius'])
    kinematic_min = robot['wheel_track_m']/2 + robot['wheel_base_m']/2/math.tan(math.radians(robot['steer_limit_deg']))
    if radius < kinematic_min or robot['max_speed_mps'] <= 0:
        raise ValueError('Invalid speed or minimum_turning_radius smaller than vehicle geometry permits')
    if min(robot['wheel_radius_m'],robot['wheel_track_m'],robot['wheel_base_m'],robot['max_wheel_rpm']) <= 0:
        raise ValueError('Wheel geometry and max RPM must be positive')
    if not 0.0 < robot['steer_limit_deg'] < 89.0:
        raise ValueError('Invalid steering limit')
    if mode != 'mapping':
        map_path = Path(val('map')).expanduser()
        if not map_path.is_file():
            raise ValueError('Saved map YAML not found: ' + str(map_path))
        m = load(map_path)
        image = Path(m['image'])
        if not image.is_absolute():
            image = map_path.parent/image
        if not image.is_file():
            raise ValueError('Map image not found: ' + str(image))
    temporary = []
    def params_file(params):
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
            yaml.safe_dump(params, f, sort_keys=False)
            temporary.append(f.name)
            return f.name
    def cleanup(event, context):
        for p in temporary:
            Path(p).unlink(missing_ok=True)
        return []
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=cleanup))]
    def include(pkg, filename, args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share(pkg))/'launch'/filename)), launch_arguments=args.items())
    lidar = load(val('lidar_config'))['ydlidar_ros2_driver_node']['ros__parameters']
    lidar.update(port=val('lidar_port'), frame_id='laser_frame')
    actions.append(Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
                        name='ydlidar_ros2_driver_node', output='screen', parameters=[lidar]))
    def mount(child, xyzrpy):
        return Node(package='tf2_ros', executable='static_transform_publisher',
                    name='mount_'+child, arguments=[v for pair in zip(
                    ['--x','--y','--z','--roll','--pitch','--yaw'], map(str,xyzrpy)) for v in pair]
                    + ['--frame-id','base_link','--child-frame-id',child])
    if flag('publish_mount_tf'):
        actions.append(mount('laser_frame', robot['laser_xyz_rpy']))
    if drive:
        actions.append(Node(package='orchard_navigation', executable='vehicle_bridge', output='screen',
                            parameters=[{k:robot[k] for k in ('wheel_radius_m','wheel_track_m','wheel_base_m',
                            'steer_limit_deg','max_wheel_rpm','max_speed_mps','minimum_turning_radius',
                            'command_timeout_s','sensor_timeout_s')}, {'serial_port': val('arduino_port'),
                            'odometry_topic': '/odom' if (imu or source=='wheel') else '/odom_rf2o',
                            'require_map_tf': mode != 'mapping'}]))
    if source == 'rf2o':
        # Do not include the old RF2O launch: this controls its TF ownership explicitly.
        actions.append(Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry', output='screen', arguments=['--ros-args','--log-level','warn'],
            parameters=[{'laser_scan_topic':'/scan','odom_topic':'/odom_rf2o',
                         'publish_tf':not imu,'base_frame_id':'base_link','odom_frame_id':'odom',
                         'init_pose_from_topic':'','freq':20.0}]))
    else:
        actions.append(Node(package='orchard_navigation', executable='wheel_odometry',
            parameters=[{'wheel_radius_m':float(robot['wheel_radius_m']),
                         'wheel_track_m':float(robot['wheel_track_m']),
                         'left_sign':float(robot['wheel_odom_left_sign']),
                         'right_sign':float(robot['wheel_odom_right_sign'])}]))
    odom_topic = '/odom_rf2o' if source == 'rf2o' else '/wheel/odom'
    # Wheel odometry always goes through EKF; RF2O goes through EKF only with IMU.
    if source == 'wheel' or imu:
        ekf = load(own/'config/ekf.yaml')['ekf_local']['ros__parameters']
        ekf.update(use_sim_time=False,map_frame='map',odom_frame='odom',base_link_frame='base_link',world_frame='odom',odom0=odom_topic)
        if imu:
            ekf['imu0']='/camera/camera/imu'
        else:
            ekf={k:v for k,v in ekf.items() if not k.startswith('imu0')}
        actions.append(Node(package='robot_localization',executable='ekf_node',name='ekf_local',
                            parameters=[ekf],remappings=[('odometry/filtered','/odom')]))
        odom_topic='/odom'
    if imu:
        if flag('start_camera'):
            actions.append(include('realsense2_camera','rs_launch.py',{
                'camera_namespace':'camera','camera_name':'camera','enable_color':'false',
                'enable_depth':'false','enable_infra':'false','enable_infra1':'false','enable_infra2':'false',
                'enable_gyro':'true','enable_accel':'true','unite_imu_method':'2','pointcloud.enable':'false'}))
        if flag('publish_mount_tf'):
            actions.append(mount('camera_link',robot['camera_xyz_rpy']))
    if mode=='mapping':
        slam = load(Path(share('slam_toolbox'))/'config/mapper_params_online_async.yaml')
        merge(slam,load(own/'config/slam.yaml'))
        actions.append(include('slam_toolbox','online_async_launch.py',{
            'use_sim_time':'false','slam_params_file':params_file(slam)}))
    else:
        nav = load(Path(share('nav2_bringup'))/'params/nav2_params.yaml')
        merge(nav,load(own/'config/nav2_overrides.yaml'))
        # Replace controller wholesale so default DWB settings do not leak into RPP.
        nav['controller_server']['ros__parameters']['FollowPath'] = load(own/'config/nav2_overrides.yaml')['controller_server']['ros__parameters']['FollowPath']
        for entry in nav.values():
            if isinstance(entry,dict) and 'ros__parameters' in entry:
                entry['ros__parameters']['use_sim_time']=False
        for k in ('local_costmap','global_costmap'):
            cp=nav[k][k]['ros__parameters']
            cp.pop('robot_radius',None)
            cp['footprint']=str(robot['footprint'])
        nav['bt_navigator']['ros__parameters'].update(
            robot_base_frame='base_link',odom_topic=odom_topic,
            default_nav_to_pose_bt_xml=str(own/'behavior_trees/to_pose.xml'),
            default_nav_through_poses_bt_xml=str(own/'behavior_trees/through_poses.xml'))
        nav['controller_server']['ros__parameters']['odom_topic']=odom_topic
        nav['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']=float(robot['max_speed_mps'])
        nav['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']=radius
        nav['planner_server']['ros__parameters']['GridBased']['analytic_expansion_max_length']=5*radius
        smooth=nav['velocity_smoother']['ros__parameters']
        smooth.update(odom_topic=odom_topic,max_velocity=[float(robot['max_speed_mps']),0.0,float(robot['max_speed_mps'])/radius],
                      min_velocity=[0.0,0.0,-float(robot['max_speed_mps'])/radius])
        file=params_file(nav)
        actions.append(include('nav2_bringup','localization_launch.py',{
            'map':str(map_path.resolve()),'params_file':file,'use_sim_time':'false',
            'autostart':'true','use_composition':'False'}))
        if mode=='navigate':
            actions.append(include('nav2_bringup','navigation_launch.py',{
                'params_file':file,'use_sim_time':'false','autostart':'true','use_composition':'False'}))
    if flag('rviz'):
        actions.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(own/'rviz/orchard.rviz')],output='log'))
    return actions


def generate_launch_description():
    own=Path(share('orchard_navigation'))
    defaults={'mode':'mapping','map':'','drive':'false','odom_source':'rf2o','use_imu':'false',
              'start_camera':'true','rviz':'true','publish_mount_tf':'true',
              'lidar_port':'/dev/ttyUSB0','arduino_port':'/dev/ttyACM0',
              'robot_config':str(own/'config/robot.yaml'),
              'lidar_config':str(own/'config/ydlidar_x4_pro.yaml')}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
                             +[OpaqueFunction(function=setup)])
