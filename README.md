# stereo_ws

ROS 2 Humble workspace for the `my_stereo` package.

## Folder Structure

```text
stereo_ws/
├── src/
│   ├── my_stereo/
│   │   ├── launch/                 # ROS 2 launch files
│   │   ├── my_stereo/              # Python nodes
│   │   │   └── config/             # Calibration YAML files
│   │   ├── resource/
│   │   ├── test/
│   │   ├── package.xml
│   │   ├── setup.cfg
│   │   └── setup.py
│   └── scripts/                    # Workspace-level helper scripts
├── data/                           # Local datasets, not tracked in Git
├── stereo_snapshots/               # Generated outputs, not tracked in Git
├── docs/                           # Repository notes
├── record_rosbag.bash              # Local recording helper
└── ost.txt                         # Reference calibration file
```

## Requirements

- Ubuntu
- ROS 2 Humble
- `colcon`
- ROS packages used in this workspace such as `rclpy`, `sensor_msgs`,
  `cv_bridge`, and `usb_cam`

## Build

```bash
cd stereo_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Run

Launch the stereo camera pipeline:

```bash
ros2 launch my_stereo stereo.launch.py
```

Run nodes individually if needed:

```bash
ros2 run my_stereo image_splitter_node
ros2 run my_stereo check_calibration
ros2 run my_stereo snapshot_validator
```

## Notes

- Calibration YAML files are included with the `my_stereo` package.
- `build/`, `install/`, `log/`, `data/`, and `stereo_snapshots/` are not meant
  to be committed.
