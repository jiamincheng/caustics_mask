# Quick Start: ORB SLAM3 Mono + EuRoC Sample + Caustics Mask

This guide uses three terminals.

## Terminal A: Start ORB SLAM3 monocular node

Open **Terminal A**:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_node_cpp --ros-args -p node_name_arg:=mono_slam_cpp
```



Keep this terminal running.

## Terminal B: Start the built in EuRoC sample driver (publishes images)

Open **Terminal B**:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_driver_node.py --ros-args -p settings_name:=EuRoC -p image_seq:=sample_euroc_MH05
```

If everything is correct, the mono driver will start publishing images, and ORB SLAM3 will start tracking and printing logs.

## Terminal C: Run a simple caustics mask node (only for feature filtering)

Open **Terminal C**:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run caustics_mask caustics_mask_node
```

This is a simplified version: it focuses on removing feature points in caustic regions.

pkill -f mono_node_cpp pkill -f mono_driver_node.py pkill -f caustics_mask_node