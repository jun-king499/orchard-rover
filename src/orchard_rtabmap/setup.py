from glob import glob
from os.path import isfile
from setuptools import setup
setup(name='orchard_rtabmap',version='0.1.0',packages=['orchard_rgbd'],
 data_files=[('share/ament_index/resource_index/packages',['resource/orchard_rtabmap']),
 ('share/orchard_rtabmap',['package.xml'])]+[('share/orchard_rtabmap/'+d,[f for f in glob(d+'/*') if isfile(f)]) for d in ['launch','config','rviz','behavior_trees']],
 install_requires=['setuptools'],zip_safe=True,maintainer='Orchard robot team',maintainer_email='maintainer@example.org',
 description='RTAB-Map RGB-D 3D orchard mapping',license='Apache-2.0',
 entry_points={'console_scripts':[
 'check_inputs = orchard_rgbd.check:main',
 'finish_map = orchard_rgbd.finish:main',
 'export_cloud = orchard_rgbd.export_cloud:main',
 'odom_relay = orchard_rgbd.odom_relay:main']})
