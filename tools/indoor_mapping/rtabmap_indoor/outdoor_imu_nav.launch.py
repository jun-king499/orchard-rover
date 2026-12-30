"""RGB-D 6DoF mapping; RF2O, AMCL and slam_toolbox are never started."""
from pathlib import Path
import math
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def merge(a,b):
    for k,v in b.items():
        if isinstance(v,dict) and isinstance(a.get(k),dict):merge(a[k],v)
        else:a[k]=v
    return a


def setup(context):
    from launch.substitutions import LaunchConfiguration
    val=lambda k:LaunchConfiguration(k).perform(context)
    def flag(k):
        if val(k).lower() not in ('true','false'):raise ValueError(k+' must be true or false')
        return val(k).lower()=='true'
    own=Path(share('orchard_rtabmap'))
    load=lambda p:yaml.safe_load(Path(p).expanduser().read_text())
    gps_mode=val('gps_mode')
    if gps_mode not in ('off','record','fuse'):raise ValueError('gps_mode must be off, record or fuse')
    if gps_mode=='fuse' and val('gps_optimizer') not in ('1','2'):raise ValueError('GPS priors require g2o=1 or GTSAM=2')
    mode=val('mode');planar=flag('planar');lidar=flag('use_lidar');imu=flag('use_imu')
    if mode not in ('mapping','localize','navigate'):raise ValueError('mode must be mapping, localize or navigate')
    if mode=='navigate' and not planar:raise ValueError('Nav2 mode requires planar:=true; use 6DoF mapping/localize for slopes or handheld motion')
    if flag('drive') and mode!='navigate':raise ValueError('drive=true supported only in navigate mode')
    if flag('drive') and not lidar:raise ValueError('Vehicle drive requires use_lidar:=true for obstacle scan input')
    if flag('drive') and val('lidar_port')==val('arduino_port'):raise ValueError('Arduino and LiDAR need distinct devices')
    database=Path(val('database')).expanduser().resolve()
    if mode=='mapping':
        if database.exists() and not flag('resume_mapping'):
            raise ValueError('Database exists. Use a NEW filename, or resume_mapping:=true to extend it. Never deleted automatically.')
        database.parent.mkdir(parents=True,exist_ok=True)
    elif not database.is_file() or database.stat().st_size==0:
        raise ValueError('Existing nonempty RTAB-Map .db required: '+str(database))
    sensor=load(val('sensors_config'))
    for key in ('camera_xyz_rpy','laser_xyz_rpy'):
        if len(sensor[key])!=6 or not all(math.isfinite(float(x)) for x in sensor[key]):raise ValueError('Invalid mount '+key)
    preview=val('preview')
    if preview not in ('none','grid','cloud'):raise ValueError('preview must be none, grid or cloud')
    actions=[];temporary=[]
    def include(pkg,filename,args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share(pkg))/'launch'/filename)),launch_arguments=args.items())
    def mount(child,values):
        args=[s for pair in zip(['--x','--y','--z','--roll','--pitch','--yaw'],map(str,values)) for s in pair]
        return Node(package='tf2_ros',executable='static_transform_publisher',name='mount_'+child,
                    arguments=args+['--frame-id','base_link','--child-frame-id',child])
    if flag('publish_mount_tf'):
        actions.append(mount('camera_link',sensor['camera_xyz_rpy']))
        if lidar:actions.append(mount('laser_frame',sensor['laser_xyz_rpy']))
    if flag('start_camera'):
        actions.append(include('realsense2_camera','rs_launch.py',{
            'camera_namespace':'camera','camera_name':'camera','enable_color':'true','enable_depth':'true',
            'depth_module.depth_profile':val('camera_profile'),'rgb_camera.color_profile':val('camera_profile'),
            'align_depth.enable':'true','enable_sync':'true','pointcloud.enable':'false',
            'enable_infra':'false','enable_infra1':'false','enable_infra2':'false',
            'enable_gyro':str(imu).lower(),'enable_accel':str(imu).lower(),
            'unite_imu_method':val('unite_imu_method')}))
    if lidar:
        lp=load(val('lidar_config'))['ydlidar_ros2_driver_node']['ros__parameters']
        lp.update(port=val('lidar_port'),frame_id='laser_frame')
        actions.append(Node(package='ydlidar_ros2_driver',executable='ydlidar_ros2_driver_node',
                            name='ydlidar_ros2_driver_node',parameters=[lp],output='screen'))
    if imu:
        actions.append(Node(package='imu_filter_madgwick',executable='imu_filter_madgwick_node',
            name='d435i_imu_filter',output='screen',parameters=[{'use_mag':False,'world_frame':'enu','publish_tf':False}],
            remappings=[('imu/data_raw',val('imu_topic')),('imu/data','/d435i/imu_filtered')]))
    images=[('rgb/image',val('rgb_topic')),('depth/image',val('depth_topic')),('rgb/camera_info',val('camera_info_topic'))]
    odom=load(own/'config/odometry.yaml')['rgbd_odometry']['ros__parameters']
    odom.update(frame_id='base_link',odom_frame_id='odom',publish_tf=False,
                approx_sync=True,approx_sync_max_interval=0.03,queue_size=5,
                qos=2,qos_camera_info=2,qos_imu=2,wait_for_transform=0.3,
                wait_imu_to_init=imu,max_update_rate=10.0)
    odom['Reg/Force3DoF']=str(planar).lower()
    actions.append(Node(package='rtabmap_odom',executable='rgbd_odometry',name='rgbd_odometry',
        output='screen',parameters=[odom],remappings=images+[
            ('odom','/vo/odom'),('odom_info','/vo/odom_info'),
            ('imu','/d435i/imu_filtered' if imu else '/unused_imu')]))
    # Reliable relay for Nav2/vehicle bridge. It never publishes a TF.
    actions.append(Node(package='orchard_rtabmap',executable='odom_relay',output='screen'))
    # Input /odom is the original vision-health relay; keep it for the bridge.
    actions.append(Node(package='robot_localization',executable='ekf_node',
        name='orchard_nav_ekf',output='screen',
        remappings=[('odometry/filtered','/odom_fused')],
        parameters=[{
            'frequency':20.0, 'two_d_mode':True, 'publish_tf':True,
            'world_frame':'odom','odom_frame':'odom','base_link_frame':'base_link',
            'odom0':'/odom','odom0_queue_size':10,
            'odom0_config':[True,True,False, False,False,True, False,False,False,
                            False,False,False, False,False,False],
            'imu0':'/d435i/imu_filtered','imu0_queue_size':40,
            'imu0_remove_gravitational_acceleration':True,
            'imu0_config':[False,False,False, False,False,False, False,False,False,
                           False,True,False, True,False,True],
        }]))
    slam=load(own/'config/rtabmap.yaml')['rtabmap']['ros__parameters']
    slam.update(frame_id='base_link',map_frame_id='map',odom_frame_id='odom',publish_tf=True,
                database_path=str(database),subscribe_depth=True,subscribe_scan=lidar,
                subscribe_odom_info=False,approx_sync=True,approx_sync_max_interval=0.15,
                queue_size=10,qos=2,qos_image=2,qos_scan=2,qos_camera_info=2,qos_odom=2,qos_imu=2,
                wait_for_transform=0.3)
    slam['Optimizer/PriorsIgnored']='false' if gps_mode=='fuse' else 'true'
    slam['Rtabmap/LoopGPS']='false'
    if gps_mode != 'off':
        slam['qos_gps']=1
        slam['Optimizer/PriorsIgnored']='false' if gps_mode=='fuse' else 'true'
        slam['Rtabmap/LoopGPS']='false'
        if gps_mode=='fuse':
            slam['Optimizer/Strategy']=val('gps_optimizer')
            slam['RGBD/MaxOdomCacheSize']='10'
            slam['RGBD/OptimizeFromGraphEnd']='false'
    # Avoid incompatible post-decimation of already smaller RGB images.
    slam['Mem/ImagePostDecimation']='1'
    if gps_mode=='fuse':
        print('WARNING: GPS antenna priors are coarse; TF is NOT a lever-arm correction.')
    slam['Mem/IncrementalMemory']='true' if mode=='mapping' else 'false'
    slam['Mem/InitWMWithAllNodes']='false' if mode=='mapping' else 'true'
    # Keep relocalization active while stationary; retain mapping motion thresholds.
    if mode in ('localize','navigate'):
        slam['RGBD/LinearUpdate']='0'
        slam['RGBD/AngularUpdate']='0'
    slam['Reg/Force3DoF']=str(planar).lower()
    slam['RGBD/ForceOdom3DoF']=str(planar).lower()
    # In 6DoF mode 2D ICP must not constrain z/roll/pitch. LiDAR still contributes to the grid.
    slam['Reg/Strategy']='2' if planar and lidar else '0'
    slam['Grid/Sensor']='2' if lidar else '1'
    actions.append(Node(package='rtabmap_slam',executable='rtabmap',name='rtabmap',output='screen',
        parameters=[slam],remappings=images+[
            ('odom','/odom_fused'),('odom_info','/vo/odom_info'),('scan','/scan_mapping'),
            ('imu','/d435i/imu_filtered' if imu else '/unused_imu'),
            ('gps/fix',val('gps_topic') if gps_mode!='off' else '/gps/disabled_fix'),
            ('grid_map','/map'),('cloud_map','/rtabmap/cloud_map'),
            ('info','/rtabmap/info'),('mapData','/rtabmap/mapData'),('initialpose','/initialpose')]))
    if mode=='navigate':
        if not lidar:raise ValueError('Nav2 profile requires use_lidar:=true')
        robot=load(val('robot_config'))
        minimum=robot['wheel_track_m']/2+robot['wheel_base_m']/2/math.tan(math.radians(robot['steer_limit_deg']))
        if robot['minimum_turning_radius']<minimum:raise ValueError('Turning radius smaller than steering geometry permits')
        nav=load(Path(share('nav2_bringup'))/'params/nav2_params.yaml')
        override=load(own/'config/nav2_overrides.yaml');merge(nav,override)
        nav['controller_server']['ros__parameters']['FollowPath']=override['controller_server']['ros__parameters']['FollowPath']
        for entry in nav.values():
            if isinstance(entry,dict) and 'ros__parameters' in entry:entry['ros__parameters']['use_sim_time']=False
        for key in ('global_costmap','local_costmap'):
            cp=nav[key][key]['ros__parameters'];cp.pop('robot_radius',None);cp['footprint']=str(robot['footprint'])
        nav['bt_navigator']['ros__parameters'].update(odom_topic='/odom_fused',robot_base_frame='base_link',
            default_nav_to_pose_bt_xml=str(own/'behavior_trees/to_pose.xml'),
            default_nav_through_poses_bt_xml=str(own/'behavior_trees/through_poses.xml'))
        nav['controller_server']['ros__parameters']['odom_topic']='/odom_fused'
        nav['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']=float(robot['max_speed_mps'])
        radius=float(robot['minimum_turning_radius']);speed=float(robot['max_speed_mps'])
        nav['planner_server']['ros__parameters']['GridBased'].update(minimum_turning_radius=radius,analytic_expansion_max_length=radius*5)
        nav['velocity_smoother']['ros__parameters'].update(odom_topic='/odom_fused',max_velocity=[speed,0.0,speed/radius],min_velocity=[0.0,0.0,-speed/radius])
        # Indoor Nav2: use the rear-filtered scan
        for cm_name in ('global_costmap', 'local_costmap'):
            cm = nav[cm_name][cm_name]['ros__parameters']
            changed = []
            for layer_name in cm.get('plugins', []):
                layer = cm.get(layer_name, {})
                sources = layer.get('observation_sources', '')
                for source in (sources.split() if isinstance(sources, str) else sources):
                    sensor = layer.get(source, {})
                    if sensor.get('data_type', 'LaserScan') == 'LaserScan' and source in layer:
                        sensor['topic'] = '/scan_mapping'
                        changed.append(f'{layer_name}.{source}')
            if not changed:
                raise ValueError(f'{cm_name}: no active LaserScan source found')
            print(f'{cm_name}: {changed} -> /scan_mapping', flush=True)
        with tempfile.NamedTemporaryFile('w',suffix='.yaml',delete=False) as f:
            yaml.safe_dump(nav,f);temporary.append(f.name);params=f.name
        # RTAB-Map provides /map and map->odom: never launch AMCL or map_server here.
        actions.append(include('nav2_bringup','navigation_launch.py',{
            'params_file':params,'use_sim_time':'false','autostart':'true','use_composition':'False'}))
        if flag('drive'):
            bridge={k:robot[k] for k in ('wheel_radius_m','wheel_track_m','wheel_base_m','steer_limit_deg',
                    'max_wheel_rpm','max_speed_mps','minimum_turning_radius','command_timeout_s','sensor_timeout_s')}
            bridge.update(serial_port=val('arduino_port'),odometry_topic='/odom',require_map_tf=True)
            actions.append(Node(package='orchard_navigation',executable='vehicle_bridge',output='screen',parameters=[bridge]))
    if preview!='none':
        actions.append(Node(package='rviz2',executable='rviz2',output='log',arguments=['-d',str(own/'rviz'/(preview+'.rviz'))]))
    def cleanup(event,ctx):
        for p in temporary:Path(p).unlink(missing_ok=True)
        return []
    actions.insert(0,RegisterEventHandler(OnShutdown(on_shutdown=cleanup)))
    print('RTAB-Map database:',database,'mode:',mode,'planar:',planar,'LiDAR:',lidar)
    return actions


def generate_launch_description():
    own=Path(share('orchard_rtabmap'))
    defaults={'gps_mode':'off','gps_optimizer':'2','gps_topic':'/gps/filtered_fix','mode':'mapping','database':str(Path.home()/'ros2_ws/maps3d/orchard_3d_01.db'),
        'resume_mapping':'false','planar':'false','use_lidar':'false','use_imu':'true',
        'start_camera':'true','publish_mount_tf':'true','preview':'none','drive':'false',
        'camera_profile':'640x480x15','unite_imu_method':'2',
        'rgb_topic':'/camera/camera/color/image_raw',
        'depth_topic':'/camera/camera/aligned_depth_to_color/image_raw',
        'camera_info_topic':'/camera/camera/color/camera_info',
        'imu_topic':'/camera/camera/imu','lidar_port':'/dev/ttyUSB0','arduino_port':'/dev/ttyACM0',
        'sensors_config':str(own/'config/sensors.yaml'),'robot_config':str(own/'config/robot.yaml'),
        'lidar_config':str(own/'config/ydlidar_x4_pro.yaml')}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
                             +[OpaqueFunction(function=setup)])
