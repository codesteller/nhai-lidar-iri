# TODO: NHAI Lidar IRI Project Tasks

## Phase 1: Ground Segmentation (Current Priority)

### 1.1 Project Structure Setup ✅
- [x] Create `src/nhai_lidar_iri/` package structure
- [x] Create `src/nhai_lidar_iri/__init__.py`
- [x] Create `src/nhai_lidar_iri/cli/` directory for CLI commands
- [x] Create `src/nhai_lidar_iri/extraction/` directory for data extraction
- [x] Create `src/nhai_lidar_iri/calibration/` directory for calibration handling
- [x] Create `src/nhai_lidar_iri/segmentation/` directory for ground segmentation
- [x] Create `src/nhai_lidar_iri/visualization/` directory for visualization tools
- [x] Create `src/nhai_lidar_iri/utils/` directory for utilities
- [x] Create `tests/` directory structure

### 1.2 Data Extraction from ROSBags
- [x] Implement rosbag2 reader utility
- [ ] Extract Lidar point clouds (`/lidar_128/points`, `/lidar_128_top/points`)
- [ ] Extract camera images (`/camera1/image_raw/compressed`, `/camera2/image_raw/compressed`)
- [ ] Extract camera calibration info (`/camera1/camera_info`, `/camera2/camera_info`)
- [ ] Extract IMU data (`/imu/data`)
- [ ] Extract GNSS data (`/gnss/fix`)
- [ ] Implement time synchronization across sensors suing timestamps (ROS time based soft synchronization)
- [ ] Implement timestamp synchronization between sensors
- [ ] Create organized output format for extracted data
- [ ] Add progress tracking with tqdm
- [ ] Implement data validation checks

### 1.3 Extrinsic Calibration Module
- [ ] Load calibration matrices from `calibration/` folder
- [ ] Parse transformation matrices (4x4 homogeneous)
- [ ] Parse URDF joint definitions
- [ ] Implement Lidar-to-Camera transformation functions
- [ ] Handle TOP sensor pair transformations
- [ ] Handle FRONT sensor pair transformations
- [ ] Create calibration validation tools
- [ ] Add unit tests for transformation accuracy

### 1.4 Ground Segmentation Algorithm
- [ ] Implement RANSAC-based plane fitting for ground detection
- [ ] Implement iterative ground plane refinement
- [ ] Add configurable parameters (distance threshold, angle threshold)
- [ ] Filter out non-ground points (vehicles, pedestrians, buildings)
- [ ] Extract road surface points from Lidar data
- [ ] Handle multi-lane scenarios
- [ ] Optimize performance for 128-channel Lidar data
- [ ] Consider alternative: Patchwork++ algorithm
- [ ] Consider alternative: Cloth Simulation Filter (CSF)

### 1.5 Validation & Visualization
- [ ] Project Lidar points onto camera images using extrinsics
- [ ] Implement color-coding for ground vs non-ground points
- [ ] Create visualization overlays (Lidar on camera image)
- [ ] Generate side-by-side comparison views
- [ ] Save validation images
- [ ] Create validation video sequences
- [ ] Add 3D visualization with Open3D
- [ ] Generate validation reports with metrics

### 1.6 CLI Implementation
- [ ] Implement `nhai-info` command for rosbag metadata
  - [ ] Display available topics
  - [ ] Show message counts per topic
  - [ ] Display recording duration
  - [ ] Show timestamp ranges
  - [ ] List sensor configurations detected
- [ ] Implement `nhai-extract` command for data extraction
  - [ ] Add topic selection options
  - [ ] Add time range filtering (--start-time, --end-time)
  - [ ] Add output directory specification
  - [ ] Add format options (PCD, NPY, images)
  - [ ] Add frame decimation options
  - [ ] Add dry-run mode
- [ ] Add comprehensive help messages
- [ ] Add logging configuration options
- [ ] Create example usage documentation

---

## Phase 2: Lidar Data Processing Pipeline

### 2.1 Noise Reduction & Filtering
- [ ] Implement statistical outlier removal
- [ ] Implement radius outlier removal
- [ ] Add voxel grid downsampling
- [ ] Implement moving average filters for temporal smoothing
- [ ] Add bilateral filtering for edge preservation
- [ ] Create configurable filter chains
- [ ] Performance optimization for real-time processing

### 2.2 Road Profile Extraction
- [ ] Extract longitudinal road profiles from ground points
- [ ] Implement lateral profile extraction (cross-sectional)
- [ ] Handle multiple lanes detection and separation
- [ ] Interpolate missing data points
- [ ] Implement profile smoothing techniques
- [ ] Add rut depth detection
- [ ] Calculate road surface roughness indicators
- [ ] Export profiles in standard formats

---

## Phase 3: IMU Integration

### 3.1 IMU Data Processing
- [ ] Parse IMU messages (orientation, acceleration, angular velocity)
- [ ] Implement coordinate frame transformations
- [ ] Add bias compensation and calibration
- [ ] Implement low-pass filtering for noise reduction

### 3.2 IMU-Lidar Fusion
- [ ] Synchronize IMU and Lidar timestamps
- [ ] Implement motion compensation for point clouds
- [ ] Use IMU for vehicle pose estimation
- [ ] Implement Extended Kalman Filter (EKF) for sensor fusion
- [ ] Add pitch/roll compensation for road profiles
- [ ] Validate fusion results
- [ ] Compare with Ouster built-in IMU vs Xsens IMU

---

## Phase 4: Quarter-Car Model Integration

### 4.1 Vehicle Dynamics Simulation
- [ ] Implement quarter-car suspension model (2-DOF)
- [ ] Define vehicle parameters (mass, suspension stiffness, damping)
- [ ] Implement differential equation solver
- [ ] Simulate vehicle response to road profiles
- [ ] Calculate suspension displacement time series
- [ ] Add configurable vehicle parameters
- [ ] Validate model against real vehicle data
- [ ] Document model assumptions and limitations

---

## Phase 5: IRI Calculation

### 5.1 IRI Algorithm Implementation
- [ ] Implement IRI calculation from road profiles
- [ ] Follow ASTM E1926 standard specifications
- [ ] Follow World Bank IRI specifications
- [ ] Calculate IRI per road segment
- [ ] Implement sliding window IRI calculation
- [ ] Add IRI classification (Good/Fair/Poor/Very Poor)
- [ ] Calculate Power Spectral Density (PSD)
- [ ] Generate IRI summary statistics
- [ ] Export results in standard formats (CSV, JSON)

### 5.2 Additional Road Quality Metrics
- [ ] Calculate Ride Number (RN)
- [ ] Calculate Profile Index (PI)
- [ ] Implement Root Mean Square (RMS) calculations
- [ ] Add wavelength-based analysis

---

## Phase 6: GNSS Integration & Georeferencing

### 6.1 GNSS Data Processing
- [ ] Parse GNSS fix messages
- [ ] Extract position (latitude, longitude, altitude)
- [ ] Extract heading information from dual antenna setup
- [ ] Implement coordinate transformations (WGS84 to local frames)

### 6.2 Georeferencing
- [ ] Georeference Lidar data using GNSS
- [ ] Create georeferenced road profiles
- [ ] Generate KML/GeoJSON outputs for mapping
- [ ] Add support for road segment identification
- [ ] Integrate with GIS systems

---

## Phase 7: Visualization & Reporting

### 7.1 Advanced Visualization Tools
- [ ] Create 3D road surface reconstruction viewer
- [ ] Implement interactive IRI visualization
- [ ] Generate heat maps for road quality
- [ ] Create longitudinal profile plots
- [ ] Create cross-sectional profile plots
- [ ] Add real-time visualization support

### 7.2 Reporting & Export
- [ ] Generate PDF reports with road quality analysis
- [ ] Create summary dashboards
- [ ] Export data in engineering formats
- [ ] Add customizable report templates
- [ ] Generate comparison reports for multiple surveys

---

## Phase 8: System Integration & Testing

### 8.1 End-to-End Pipeline
- [ ] Integrate all modules into unified pipeline
- [ ] Create configuration system (YAML-based)
- [ ] Implement batch processing capability
- [ ] Add resume functionality for interrupted processing
- [ ] Create pipeline orchestration tools

### 8.2 Testing & Validation
- [ ] Create unit tests for all modules
- [ ] Add integration tests
- [ ] Test with real-world rosbag data
- [ ] Compare results with ground truth measurements
- [ ] Validate against commercial IRI systems
- [ ] Performance benchmarking and optimization
- [ ] Memory usage optimization
- [ ] Multi-threading support

### 8.3 Documentation
- [ ] Complete API documentation
- [ ] Create user guide
- [ ] Add tutorial notebooks
- [ ] Document calibration procedures
- [ ] Create troubleshooting guide
- [ ] Add example workflows

---

## Phase 9: Deployment & Production

### 9.1 Production Readiness
- [ ] Optimize Docker image size
- [ ] Add CI/CD pipeline
- [ ] Create deployment scripts
- [ ] Add monitoring and logging
- [ ] Implement error handling and recovery

### 9.2 User Interface
- [ ] Create web-based dashboard (optional)
- [ ] Add REST API for remote processing (optional)
- [ ] Create GUI for parameter configuration (optional)

---

## Notes & Ideas

### Future Enhancements
- [ ] Support for other Lidar sensor types (Velodyne, Livox)
- [ ] Real-time processing mode
- [ ] Deep learning-based ground segmentation
- [ ] Automatic pothole detection
- [ ] Crack detection integration
- [ ] Lane marking detection
- [ ] Support for additional IRI calculation methods
- [ ] Cloud processing support

### Performance Targets
- Process 1 hour of data in < 10 minutes
- Support real-time visualization at 10 Hz
- Handle point clouds up to 2M points per frame

### Quality Metrics
- Ground segmentation accuracy > 95%
- IRI calculation error < 5% vs reference systems
- Timestamp sync precision < 10ms
