# Outdoor ROS2 Unmanned Vehicle Race

ROS2-based autonomous racecar workspace for the Outdoor ROS Unmanned Vehicle Race in the 19th National Undergraduate Intelligent Vehicle Competition.

## Role

Upper-Computer Algorithm Developer, Hubei Third Prize.

## Project Overview

The vehicle uses an Ackermann chassis with LiDAR, odometry, IMU, and monocular-camera inputs. The software stack supports first-lap mapping and cone-edge following, then switches to autonomous navigation using the generated 2D grid map.

## My Contributions

- Developed upper-computer algorithms for perception, mapping, navigation, and control.
- Implemented LiDAR-based cone-edge following and first-lap map building.
- Deployed and tuned Cartographer SLAM for stable 2D grid-map generation.
- Used TF coordinate transforms to support localization and behavior switching.
- Tuned Navigation2 with SmacPlannerHybrid and DWB planners.
- Wrote PID-based navigation control and OpenCV / YOLO perception nodes for lane recognition and precision stopping.

## Technical Stack

- ROS2
- Navigation2
- Cartographer SLAM
- OpenCV
- YOLO
- C++ / Python
- PID control
- LiDAR / IMU / odometry / monocular camera

## Repository Structure

- `src/`: ROS2 packages and source code.
- `car.sh`: vehicle startup script.
- `gmapping.sh`: mapping script.
- `nav.sh`: navigation script.
- `nav_one.sh`: single-run navigation script.
- `racecar_init.sh`: initialization script.
- `save.sh`: map or runtime-output saving script.

## Notes

Generated `build/`, `install/`, and `log/` folders are intentionally excluded. Large model and runtime artifacts are also excluded so the repository remains reviewable through GitHub.
