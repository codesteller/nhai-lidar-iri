#!/bin/bash

# Build the docker image
# docker build -t nhai-lidar-iri:latest -f docker/Dockerfile .

CONTAINER_NAME="nhai-lidar-iri-dev"

# Check if container is already running
if [ "$(docker ps -q -f name=$CONTAINER_NAME)" ]; then
    echo "Container '$CONTAINER_NAME' is already running. Opening new bash shell..."
    docker exec -it $CONTAINER_NAME /bin/bash
else
    echo "Starting new container '$CONTAINER_NAME'..."
    
    # Allow X11 forwarding
    xhost +local:docker
    
    # Run the container
    # --name: Name the container for easy access
    # --gpus all: Access all GPUs
    # --net=host: Share network stack (useful for ROS)
    # -p 5678:5678: Expose debugpy port for remote debugging
    # -v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY=$DISPLAY: Display forwarding
    # -v $(pwd):/workspace: Mount current directory to workspace
    docker run -it --rm \
        --name $CONTAINER_NAME \
        --runtime=nvidia \
        --gpus all \
        --net=host \
        --privileged \
        -e DISPLAY=$DISPLAY \
        -e QT_X11_NO_MITSHM=1 \
        -p 5678:5678 \
        -v /tmp/.X11-unix:/tmp/.X11-unix \
        -v $(pwd):/workspace \
        -v /home/pallab/Dataset/NHAI_rosbags:/workspace/NHAI_rosbags \
        codesteller/lidar-processing-humble-22.04:latest \
        /bin/bash
fi


# docker run -it --rm \
#     --gpus all \
#     --net=host \
#     --privileged \
#     -e DISPLAY=$DISPLAY \
#     -e QT_X11_NO_MITSHM=1 \
#     -v /tmp/.X11-unix:/tmp/.X11-unix \
#     -v $(pwd):/workspace \
#     nvcr.io/nvidia/isaac/ros:x86_64-ros2_humble_f247dd1051869171c3fc53bb35f6b907 \
#     /bin/bash