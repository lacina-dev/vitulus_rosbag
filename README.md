# vitulus_rosbag

A modular, topic-controlled rosbag recording manager for the Vitulus robot.
Recording sessions are started and stopped via ROS topics, each recorder type
writes to its own sub-directory, and every bag file is created with LZ4
compression by default.

New recorder types can be added by adding a YAML entry and (optionally) a
Python subclass — no node code changes required.

---

## Package structure

```
vitulus_rosbag/
├── config/
│   └── recorders.yaml          ← recorder definitions (topics, FPS, output dir)
├── launch/
│   └── vitulus_rosbag.launch   ← standalone launch file
├── scripts/
│   └── vitulus_rosbag_node.py  ← ROS node entry-point
└── src/vitulus_rosbag/
    ├── recorder_base.py        ← BagRecorder base class (all logic here)
    └── recorders/
        └── d435_recorder.py    ← D435Recorder subclass (extendable)
```

---

## How it works

### Node

`vitulus_rosbag_node` loads `recorders.yaml` at startup, instantiates every
configured recorder and then calls `rospy.spin()`.  Each recorder:

1. Creates its output directory (`<rosbag_base_dir>/<subdir>/`) if needed.
2. Subscribes to its three control topics.
3. Does **nothing** until a `true` message arrives on its `/record` topic.

### Bag files

Files are named `<name>_YYYY-MM-DD_HH-MM-SS.bag` and compressed with **LZ4**
(configurable per run via the YAML `compression` key).

Output directory layout:

```
~/rosbags/
└── d435/
    ├── d435_2026-04-10_14-30-00.bag
    └── d435_2026-04-10_15-01-42.bag
```

---

## Configured recorders

| Name   | Sub-dir | Default FPS | Topics recorded |
|--------|---------|-------------|-----------------|
| `d435` | `d435`  | 5.0 Hz      | `/d435/color/image_raw` · `/d435/aligned_depth_to_color/image_raw` · `/d435/color/camera_info` |

---

## Control topics

Each recorder exposes three topics under `/<node_namespace>/<name>/`:

| Topic | Type | Purpose |
|-------|------|---------|
| `/<ns>/<name>/record`  | `std_msgs/Bool`   | `true` = start, `false` = stop |
| `/<ns>/<name>/set_fps` | `std_msgs/Float32`| Throttle rate in Hz; `<= 0` = no throttle (every message) |
| `/<ns>/<name>/status`  | `std_msgs/String` | Latched status string (published at 1 Hz) |

Default namespace: `/vitulus_rosbag`.

---

## Quick start

### Start / stop D435 recording

```bash
# Start recording
rostopic pub -1 /vitulus_rosbag/d435/record std_msgs/Bool "data: true"

# Stop recording
rostopic pub -1 /vitulus_rosbag/d435/record std_msgs/Bool "data: false"
```

### Change FPS (e.g. 10 fps)

```bash
rostopic pub -1 /vitulus_rosbag/d435/set_fps std_msgs/Float32 "data: 10.0"
```

### Monitor status

```bash
rostopic echo /vitulus_rosbag/d435/status
```

### Inspect a recorded bag

```bash
rosbag info ~/rosbags/d435/<filename>.bag
rosbag play  ~/rosbags/d435/<filename>.bag
```

---

## Launch

The node is included in `vitulus_start.launch` and starts automatically with
the robot.  It can also be launched standalone:

```bash
roslaunch vitulus_rosbag vitulus_rosbag.launch
```

To use a custom config:

```bash
roslaunch vitulus_rosbag vitulus_rosbag.launch config:=/path/to/my_recorders.yaml
```

---

## Adding a new recorder type

### 1. (Optional) Create a subclass

```python
# src/vitulus_rosbag/recorders/lidar_recorder.py
from vitulus_rosbag.recorder_base import BagRecorder

class LidarRecorder(BagRecorder):
    """Recorder for RPLiDAR topics. Add overrides here if needed."""
    pass
```

### 2. Add an entry to `config/recorders.yaml`

```yaml
- name: "lidar"
  description: "RPLiDAR 2D scan"
  subdir: "lidar"
  default_fps: 10.0
  type: "vitulus_rosbag.recorders.lidar_recorder.LidarRecorder"
  topics:
    - /rplidar/scan
    - /rplidar/scan_filtered
```

Omit `type` (or leave it blank) to use the generic `BagRecorder` directly.

### 3. Rebuild and restart

```bash
catkin build vitulus_rosbag
rvi
```

The new recorder is then controlled at `/vitulus_rosbag/lidar/record`, etc.

---

## Configuration reference (`recorders.yaml`)

| Key | Default | Description |
|-----|---------|-------------|
| `rosbag_base_dir` | `~/rosbags` | Root output directory |
| `compression` | `lz4` | `lz4` / `bz2` / `none` |
| `node_namespace` | `vitulus_rosbag` | ROS topic prefix |
| `recorders[].name` | — | Short identifier (used in topic names and file names) |
| `recorders[].subdir` | `name` | Sub-directory under `rosbag_base_dir` |
| `recorders[].default_fps` | `1.0` | Initial FPS throttle (changeable at runtime); per topic, a message closer than 1/fps after the last written one is dropped; `0` (or negative) = no throttle |
| `recorders[].type` | `BagRecorder` | Fully-qualified Python class path |
| `recorders[].topics` | — | List of ROS topics to record |

---

## Dependencies

- `rospy`
- `std_msgs`
- `sensor_msgs`
- `rosbag` (part of `ros-noetic-ros-base`)
- `PyYAML`
