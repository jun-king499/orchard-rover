from setuptools import setup
setup(name='rover_wheel_odom', version='0.1.0', packages=['rover_wheel_odom'],
 data_files=[('share/ament_index/resource_index/packages',['resource/rover_wheel_odom']),
 ('share/rover_wheel_odom',['package.xml'])],
 install_requires=['setuptools'], zip_safe=True,
 maintainer='rover', maintainer_email='maintainer@example.org',
 description='Read-only middle-wheel odometry diagnostic', license='MIT',
 entry_points={'console_scripts':['wheel_odom = rover_wheel_odom.node:main']})
