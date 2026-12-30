from setuptools import setup
from glob import glob
setup(name='gps_rtk',version='0.3.0',packages=['gps_rtk'],
 data_files=[('share/ament_index/resource_index/packages',['resource/gps_rtk']),
 ('share/gps_rtk',['package.xml']),('share/gps_rtk/launch',glob('launch/*.launch.py'))],
 install_requires=['setuptools'],zip_safe=True,maintainer='mcl',maintainer_email='maintainer@example.org',
 description='F9P NTRIP and guarded RTAB-Map GPS input',license='Apache-2.0',
 entry_points={'console_scripts':['fix_gate = gps_rtk.fix_gate:main']})
