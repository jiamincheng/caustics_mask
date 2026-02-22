Quick Start: Caustics Mask + ORB SLAM3 (ROS 2 Jazzy)

This guide runs ORB SLAM3 with a caustics mask.
The mask is used to filter ORB keypoints.

Mask meaning:
- pixel 255 = clean region (ORB is allowed)
- pixel 0 = caustics region (ORB will be filtered)

### Caustics Mask Detection Logic

We detect caustics using two rules.

#### 1) Very Bright Regions

From the grayscale image, take pixels brighter than a percentile threshold.
Default:

- `bright_pct = 95`  
Meaning: top 5% brightest pixels are marked as caustics.

#### 2) High Frequency Flicker Regions

Steps:
1. Apply a large Gaussian blur to get low frequency brightness.
2. Compute high frequency part: `hf = original - low_freq`.
3. Regions with large high frequency energy AND not too dark are marked as caustics.

Default:
- `blur_sigma = 25`
- `energy_pct = 85`
- `hf_bright_pct = 40`

#### Final Mask Post Processing

After combining the two masks:
1. Morphology close
2. Dilate
3. Remove very small blobs

Output mask meaning stays the same:
- 255 clean
- 0 caustics

### Build

```bash
cd ~/ros2_ws
colcon build --packages-select ros2_orb_slam3

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

### Run

**Terminal A: Run ORB SLAM3**

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_node_cpp
```

**Terminal B: Run Dataset Driver (Publish Images)**

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ros2_orb_slam3 mono_driver_node.py --ros-args -p settings_name:=EuRoC -p image_seq:=sample_euroc_MH05
```

**Terminal C: Run Caustics Mask Node (Publish mask)**

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/caustics_mask_node.py --ros-args -p image_topic:=/mono_py_driver/img_msg -p mask_topic:=/caustics/mask
```

**Terminal D: Run Mask Viewer**

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/caustics_mask/caustics_mask/mask_viewer.py
```
