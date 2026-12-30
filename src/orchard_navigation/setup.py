from glob import glob
from os.path import isfile
from setuptools import setup
setup(name='orchard_navigation', version='0.1.0', packages=['rover_navigation'],
      data_files=[('share/ament_index/resource_index/packages',['resource/orchard_navigation']),
                  ('share/orchard_navigation',['package.xml'])] +
                 [('share/orchard_navigation/'+d,[f for f in glob(d+'/*') if isfile(f)]) for d in ['launch','config','behavior_trees','rviz']],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Orchard robot team', maintainer_email='maintainer@example.org',
      description='Orchard mapping, AMCL and Nav2',license='Apache-2.0',
      entry_points={'console_scripts':[
       'vehicle_bridge = rover_navigation.bridge:main',
       'wheel_odometry = rover_navigation.wheel_odometry:main',
       'save_map = rover_navigation.save_map:main',
       'waypoints = rover_navigation.waypoints:main',
       'check_system = rover_navigation.check:main']})
