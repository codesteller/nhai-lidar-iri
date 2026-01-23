# Road IRI Computation from 128 Channel Lidar Sensor Data
This repository contains code and documentation for computing road IRI (International Roughness Index) using data collected from a 128 channel Lidar sensor. The IRI is a standard measure used to evaluate the smoothness of road surfaces, which is crucial for vehicle dynamics, ride quality, and road maintenance planning.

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