# Orchard Rover

A six-wheel-drive, four-wheel-steering rocker–bogie rover for orchard research.
A Jetson Orin Nano runs ROS 2 Humble on Ubuntu 22.04. An Arduino Mega 2560 handles wheel speed and steering control.

![Wheel layout and controllers](docs/Rover_Hardware.png)

## Source layout

| Path | Purpose |
| --- | --- |
| `src/rover_bridge` | USB serial interface, Ackermann steering, keyboard teleoperation and pivot commands |
| `src/rover_wheel_odom` | Encoder-based odometry |
| `src/orchard_mapping` | 2D mapping and odometry launch files |
| `src/orchard_navigation` | Navigation, waypoint handling and an alternative serial bridge |
| `src/orchard_rtabmap`, `src/depth_camera` | RGB-D mapping, sensor launch and point cloud export |
| `src/gps_rtk`, `tools/` | GPS quality checks, field experiments and attitude logging |
| `firmware/rover_controller_v6_pivot_fixed` | Arduino sketch for the Mega 2560 |

[Software diagram](docs/Rover_Software.png) · [Power and signals](docs/Rover_Wiring.png)

## Thesis experiments

Entry points used for each test in the master's thesis (paths relative to the repository root).

| Thesis section | Test | Entry point |
| --- | --- | --- |
| 3.2, 3.3, 3.4.1 | Manual driving tests (indoor driving, uneven terrain, slope and point turning) | `src/rover_bridge/launch/teleop_test.launch.py` |
| 3.3 | Body tilt measurement | `tools/body_tilt_logger_v1` |
| 3.5.2 | Outdoor 3D mapping | `src/orchard_rtabmap/launch/bringup.launch.py` (`mode:=mapping`) |
| 3.5.4 | Localization on the saved map | `src/orchard_rtabmap/launch/bringup.launch.py` (`mode:=localize`) |
| 3.6.2 | Indoor mapping | `tools/indoor_mapping/rtabmap_indoor/indoor.launch.py` (`mode:=mapping`) |
| 3.6.3 | Indoor path driving | `tools/orchard_nav.sh` |
| 3.6.4 | Outdoor path driving | `tools/orchard_outdoor.sh` |
| 3.6.6 | Outdoor path driving with GPS-RTK-based localization | `tools/orchard_outdoor_rtk.sh` (`tools/orchard_rtk_v1`) |

## Build the bridge

Use a separate workspace for this snapshot. From the repository root, with ROS 2 Humble, colcon and rosdep installed and initialized:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/rover_bridge --ignore-src -r -y
colcon build --symlink-install --packages-select rover_bridge
source install/setup.bash
ros2 pkg executables rover_bridge
```

Open the matching .ino in Arduino IDE with the Mega 2560 target and Servo library. Check pin assignments, encoder polarity, neutral pulses and steering alignment against your hardware before flashing. For the first connection isolate motor power. Confirm the USB device before starting the bridge:

```bash
ls -l /dev/serial/by-id/
ros2 launch rover_bridge bridge.launch.py serial_port:=/dev/ttyUSB0
```

Replace the example port as needed. Run only one serial bridge at a time. The standalone bridge starts disabled. Check `/joint_states` before enabling movement. Steering is referenced to the current position on enable.

## Serial interface

115200 baud, newline-terminated ASCII. Drive order: FL, FR, ML, MR, RL, RR. Steering order: FL, FR, RL, RR.

| Frame | Meaning |
| --- | --- |
| `V` + 6 values | Wheel speed targets (rpm) |
| `S` + 4 values | Steering targets (degrees) |
| `E 0` / `E 1` | Disable / enable |
| `P L` / `P R` | Pivot steering presets |
| `T <ms> V … S … E <state>` | Measured wheel speeds, angles and enable state |

## Host tests

Run at the repository root with Python 3 and NumPy:

```bash
PYTHONPATH=src/orchard_navigation python3 -m unittest discover -s src/orchard_navigation/tests
PYTHONPATH=src/orchard_rtabmap python3 -m unittest discover -s src/orchard_rtabmap/tests
```

## Field configuration

This is a source snapshot, not a complete Jetson image. Install sensor drivers separately (YDLIDAR X4 Pro, RealSense D435i, u-blox). Select the appropriate RF2O, SLAM Toolbox, Nav2 or RTAB-Map dependencies for the experiment. Some field scripts assume ~/ros2_ws and site-specific device paths. Inspect them before use.

Maps, recordings, GPS anchors and private NTRIP integration are excluded. GPS-dependent workflows need local configuration and a GNSS correction source. The NTRIP relay entry and dependent outdoor_slam launch were omitted from this export. Alternative launch configurations represent different experiments, not one simultaneous deployment.
