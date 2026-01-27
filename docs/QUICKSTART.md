# NHAI Lidar IRI - Quick Start Guide

## Overview

The NHAI Lidar IRI toolset provides utilities to process and analyze road surface data from Lidar sensors. This guide shows you how to quickly visualize and inspect your rosbag data.

## Installation

The package is already installed in the Docker environment. If you need to reinstall:

```bash
pip install -e .
```

## Available Commands

### 1. `nhai-info` - Inspect ROSBag Metadata

Display information about a rosbag file without extracting data.

**Basic usage:**
```bash
nhai-info /path/to/rosbag
```

**Show sensor topics:**
```bash
nhai-info /path/to/rosbag --sensors
```

**Show all topics with details:**
```bash
nhai-info /path/to/rosbag --topics
```

**Show everything:**
```bash
nhai-info /path/to/rosbag --detailed
```

**Example output:**
```
======================================================================
NHAI Lidar IRI - ROSBag Information
======================================================================

Path:        NHAI_rosbags/rosbag2_2026_01_14-14_51_24
Duration:    899.87 seconds
Start Time:  1768382484.401 sec
End Time:    1768383384.271 sec
Messages:    4,691,707
Storage:     mcap
Topics:      46
```

---

### 2. `nhai-view` - Visualize Sensor Data

Visualize camera and lidar data directly from rosbag without extraction.

#### View a Camera Stream

```bash
nhai-view /path/to/rosbag --camera /camera1/image_raw/compressed
```

**With frame skipping (faster playback):**
```bash
nhai-view /path/to/rosbag --camera /camera1/image_raw/compressed --skip 10
```

**Controls:**
- `SPACE` - Pause/Resume
- `N` - Next frame (when paused)
- `Q` - Quit

#### View Multiple Cameras Simultaneously

```bash
nhai-view /path/to/rosbag --cameras /camera1/image_raw/compressed /camera2/image_raw/compressed
```

#### View Lidar Point Cloud

```bash
nhai-view /path/to/rosbag --lidar /lidar_128/points
```

**With custom point size:**
```bash
nhai-view /path/to/rosbag --lidar /lidar_128/points --point-size 2.0
```

**Controls:**
- `SPACE` - Next frame
- `Q` - Quit
- `Mouse` - Rotate/Pan/Zoom view

---

### 3. `nhai-extract` - Extract Data from ROSBag

*(Coming soon)* Extract sensor data from rosbag to disk for offline processing.

```bash
nhai-extract /path/to/rosbag -o extracted_data/
```

---

## Common Workflows

### Workflow 1: Quick Data Inspection

1. **Check what's in the bag:**
   ```bash
   nhai-info NHAI_rosbags/rosbag2_2026_01_14-14_51_24/ --sensors
   ```

2. **View camera data:**
   ```bash
   nhai-view NHAI_rosbags/rosbag2_2026_01_14-14_51_24/ \
       --camera /camera1/image_raw/compressed --skip 10
   ```

3. **View lidar data:**
   ```bash
   nhai-view NHAI_rosbags/rosbag2_2026_01_14-14_51_24/ \
       --lidar /lidar_128/points --skip 5
   ```

### Workflow 2: Multi-Camera Comparison

View both cameras side-by-side to check synchronization:

```bash
nhai-view NHAI_rosbags/rosbag2_2026_01_14-14_51_24/ \
    --cameras /camera1/image_raw/compressed /camera2/image_raw/compressed
```

### Workflow 3: Detailed Analysis

1. Get bag statistics
2. Visualize specific sensors
3. Extract data for offline processing (coming soon)
4. Run ground segmentation (coming soon)
5. Generate IRI reports (coming soon)

---

## Expected Sensor Topics

The system expects the following sensor topics:

| Sensor | Topic | Type |
|--------|-------|------|
| Lidar (Top) | `/lidar_128_top/points` | sensor_msgs/msg/PointCloud2 |
| Lidar (Front) | `/lidar_128/points` | sensor_msgs/msg/PointCloud2 |
| Camera (Top) | `/camera1/image_raw/compressed` | sensor_msgs/msg/CompressedImage |
| Camera (Front) | `/camera2/image_raw/compressed` | sensor_msgs/msg/CompressedImage |
| Camera Info (Top) | `/camera1/camera_info` | sensor_msgs/msg/CameraInfo |
| Camera Info (Front) | `/camera2/camera_info` | sensor_msgs/msg/CameraInfo |
| IMU | `/imu/data` | sensor_msgs/msg/Imu |
| GNSS | `/gnss/fix` | sensor_msgs/msg/NavSatFix |

---

## Troubleshooting

### "rosbag2_py is not available"

Make sure ROS2 is sourced:
```bash
source /opt/ros/humble/setup.bash
```

### "OpenCV is not available"

OpenCV should be installed in the Docker environment. If not:
```bash
pip install opencv-python
```

### "Open3D is not available"

For point cloud visualization:
```bash
pip install open3d
```

### Visualization window doesn't appear

If running in Docker, make sure X11 forwarding is enabled:
```bash
xhost +local:docker
```

And the container is run with display forwarding (already configured in `run_docker.sh`).

---

## Tips

1. **Use `--skip` for faster playback** when you have high-frequency data
2. **Use `--sensors` flag with `nhai-info`** to quickly identify available sensor topics
3. **Pause visualization** (SPACE key) to inspect specific frames
4. **Start with frame skipping** (`--skip 30`) then reduce it for detailed viewing

---

## Next Steps

- [ ] Extract data for offline processing
- [ ] Run ground segmentation
- [ ] Generate calibration validation visualizations
- [ ] Calculate IRI from road profiles

See [TODO.md](TODO.md) for the complete roadmap.
