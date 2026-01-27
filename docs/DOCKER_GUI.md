# Docker GUI Support

This Docker image includes OpenCV and Open3D with GUI support for visualization.

## Requirements

- X11 forwarding configured on host
- GPU support (NVIDIA drivers + nvidia-docker2)

## Using GUI Applications

### 1. Enable X11 Forwarding (One-time setup per session)

```bash
xhost +local:docker
```

### 2. Run Container

The `run_docker.sh` script already includes the necessary flags:

```bash
./run_docker.sh
```

### 3. Test GUI Support

Inside the container:

```bash
# Test X11
xclock

# Test OpenCV GUI
python3 -c "import cv2; print('GUI available:', cv2.getBuildInformation().find('GTK') != -1)"

# Test with actual visualization
nhai-view NHAI_rosbags/rosbag2_2026_01_14-14_51_24/ \
    --camera /camera1/image_raw/compressed \
    --skip 100
```

## Troubleshooting

### "cannot open display" Error

```bash
# On host machine:
xhost +local:docker

# Verify DISPLAY variable in container:
echo $DISPLAY
```

### "QXcbConnection: Could not connect to display"

Check that X11 socket is mounted:
```bash
ls -la /tmp/.X11-unix/
```

### GUI still not working

Use the `--save` option for headless mode:
```bash
nhai-view NHAI_rosbags/... --camera /camera1/image_raw/compressed \
    --skip 100 --save data/frames --max-frames 10
```

## Manual Docker Run (without script)

```bash
docker run -it --rm \
    --runtime=nvidia \
    --gpus all \
    --net=host \
    -e DISPLAY=$DISPLAY \
    -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v $(pwd):/workspace \
    nhai-lidar-iri:latest \
    /bin/bash
```

## Docker Build

To rebuild with GUI support:

```bash
docker build -t nhai-lidar-iri:latest -f docker/Dockerfile .
```

Note: Building OpenCV with GUI support adds ~5-10 minutes to build time.
