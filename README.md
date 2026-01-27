# Road IRI Computation from 128 Channel Lidar Sensor Data
This repository contains code and documentation for computing road IRI (International Roughness Index) using data collected from a 128 channel Lidar sensor. The IRI is a standard measure used to evaluate the smoothness of road surfaces, which is crucial for vehicle dynamics, ride quality, and road maintenance planning.

## Documentation

📋 **[TODO List](docs/TODO.md)** - Track project progress and upcoming tasks

🚀 **[Quick Start Guide](docs/QUICKSTART.md)** - Get started with visualization and data inspection

🐳 **[Docker GUI Setup](docs/DOCKER_GUI.md)** - Configure Docker with GUI support for visualization

## Features
- **Lidar-Camera Extrinsic Calibration**: Tools to perform extrinsic calibration between Lidar and camera sensors to ensure accurate data alignment.
- **Ground Segmentation**: Algorithms to segment ground points from Lidar data, isolating the road surface for analysis.
- **Lidar Data Processing**: Efficiently process raw Lidar point cloud data to extract road surface profiles.
- **Data Filtering and Noise Reduction**: Apply advanced filtering techniques to enhance the quality of Lidar data.
- **Road Profile Extraction**: Generate accurate road surface profiles from the processed Lidar data.
- **Lidar-IMU Fusion**: Integrate Lidar data with IMU (Inertial Measurement Unit) readings to improve the accuracy of road profile measurements.
- **Quarter-Car Model Integration**: Incorporate a quarter-car model to simulate vehicle response based on the computed IRI.
- **IRI Calculation**: Implement algorithms to compute the IRI from the processed road profiles and Quarter-Car model outputs.
- **Visualization**: Tools to visualize the road surface and IRI results for better interpretation.
- **Configurable Parameters**: Easily adjust parameters for different road conditions and sensor configurations.

## Sensor Suite and Sensor Setup
The sensor suite and data collection setup includes 2 Lidar sensors, 2 cameras, an IMU, and a GNSS receiver mounted on a vehicle as described below:
- **Lidar Sensor (TOP)**
    - Ouster OS0-128, a high-resolution 128 channel Lidar sensor mounted on the top of the vehicle aligned to the vehicle center line and towards the front placed about 15cm from the edge of the roof and windshield.
    - Provides detailed 3D point cloud data of the surrounding environment.
    - ROS Topic Header: `/lidar_128_top`
    - Point Cloud Topic: `/lidar_128_top/points`
- **Cameras (TOP)**
    - ECON STURDeCAM31_CUOAGX - 3MP 128 deg HFOV HDR LFM Global Shutter GMSL2 Camera
    - Positioned to capture the road ahead, aligned with the vehicle's forward direction and placed 7cm above the TOP Lidar sensor.
    - ROS Topic Header: `/camera1`
    - Image Topic: `/camera1/image_raw/compressed`
    - Image Camera Info Topic: `/camera1/image_raw/camera_info`
- **Lidar Sensor (FRONT Bumper)**
    - Ouster OS0-128, a high-resolution 128 channel Lidar sensor mounted on the front bumper of the vehicle about 1.2m above ground level with 30 deg downward tilt to focus on the near road and having a blind spot of 0nly 0.5m in front of the vehicle.
    - Provides detailed 3D point cloud data of the road surface directly in front of the vehicle.
    - ROS Topic Header: `//lidar_128`
    - Point Cloud Topic: `/lidar_128/points`
- **Cameras (FRONT Bumper)**
    - ECON STURDeCAM31_CUOAGX - 3MP 128 deg HFOV HDR LFM Global Shutter GMSL2 Camera
    - Positioned to capture the road directly in front of the vehicle, aligned with the vehicle's forward direction and placed 7 cm above the FRONT Lidar sensor which give about 0.5m of blind spot in front of the vehicle.
    - ROS Topic Header: `/camera2`
    - Image Topic: `/camera2/image_raw/compressed`
    - Image Camera Info Topic: `/camera2/image_raw/camera_info`
- **IMU Sensor**
    - Xsens MTi-30 IMU, mounted near the vehicle's center of gravity to accurately capture vehicle dynamics.
    - Provides orientation and acceleration data to complement Lidar measurements.
    - ROS Topic Header: `/imu`
    - IMU Data Topic: `/imu/data`
    - Alternatively, both Ouster IMU, the topic would be `/lidar_128/imu` and `/lidar_128_top/imu` respectively, can also be used for fusion with Lidar data for better accuracy.
- **GNSS Sensor**
    - Novatel PwrPak7 GNSS receiver, mounted on the vehicle roof to provide precise positioning data. The two GNSS antenna are mounted about 1m apart to provide heading information as well. 
    - Assists in georeferencing Lidar and camera data for accurate mapping and analysis.
    - ROS Topic Header: `/gnss`
    - GNSS Data Topic: `/gnss/fix`

## TODO
- [ ] Extract Ground Segmentation
    - [ ] Extract Lidar and Image Data from the ROSBags
    - [ ] Use Extrinsic Calibration to Align Lidar and Camera Data
    - [ ] Implement Ground Segmentation Algorithm to Isolate Road Surface Points from Lidar Data
    - [ ] Validate Ground Segmentation Results with Visualizations on the Aligned Lidar and Camera Data
- [ ] Implement Lidar Data Processing Pipeline to extract road profiles
    - [ ] Develop Data Filtering and Noise Reduction Techniques
    - [ ] Create Road Profile Extraction Methods
- [ ] Integrate IMU Data for Enhanced Road Profile Accuracy
- [ ] Develop Quarter-Car Model for Vehicle Dynamics Simulation
- [ ] Implement IRI Calculation Algorithm
- [ ] Create Visualization Tools for Road Surface and IRI Results
- [ ] Test and Validate the Complete System with Real-world Data

## Setting up the environment

### Docker
To build the Docker image for this project, run the following command:
```bash
docker build -t codesteller/lidar-processing-humble-22.04:latest -f docker/Dockerfile .
``` 
This command will create a Docker image named `codesteller/lidar-processing-humble-22.04` with the `latest` tag, based on the specifications defined in the `Dockerfile`.

To run a container from the built image, use the following command:
```bash
./run_docker.sh
```
or 
```bash
# Allow X11 forwarding
xhost +local:docker

# Run the container
# --gpus all: Access all GPUs
# --net=host: Share network stack (useful for ROS)
# -v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY=$DISPLAY: Display forwarding
# -v $(pwd):/workspace: Mount current directory to workspace
docker run -it --rm \
    --gpus all \
    --net=host \
    --privileged \
    -e DISPLAY=$DISPLAY \
    -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v $(pwd):/workspace \
    codesteller/lidar-processing-humble-22.04:latest \
    /bin/bash
```
This command will start an interactive terminal session inside the Docker container, allowing you to work within the environment set up for Lidar data processing.

### Local Setup
To set up the local development environment, follow these steps:
1. Install ROS Humble on Ubuntu 22.04 by following the official ROS installation guide.
2. Install necessary dependencies:
    - ROS2 Humble packages
    - PCL (Point Cloud Library)
    - OpenCV > 4.8
    - Eigen3
    - CMake >= 3.16
    - Open3D
    - Ouster SDK
3. Clone this repository into your ROS workspace: 
    ```bash
    source /opt/ros/humble/setup.bash
    git clone https://github.com/codesteller/nhai-lidar-iri.git
    cd nhai-lidar-iri
    git checkout feature/extract-ground-segmentation
    ```
4. Install python packages:
    ```bash
    pip install -e .
    ```
5. Run the Data Extraction script:
    ```bash
    python3 scripts/extract_lidar_image_data.py --rosbag_path <path_to_rosbag> --output_dir <output_directory>
    ```



 