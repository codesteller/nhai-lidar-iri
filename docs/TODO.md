# TODO: NHAI Lidar IRI Project Tasks

## Recent Achievements 🎉

### Time-Window Data Extraction (Completed: Jan 27, 2026)
Successfully implemented comprehensive time-window extraction for all sensors:

**Features Implemented:**
- ✅ Time-window filtering for all sensor types (IMU, GNSS, cameras, lidars)
- ✅ HDF5 storage for time-series data (IMU at 201.6 Hz, GNSS at 10 Hz)
- ✅ Camera image extraction with time filtering (JPEG format, ~30 Hz)
- ✅ LiDAR point cloud extraction with time filtering (PLY format, ~8 Hz)
- ✅ Fixed critical timestamp bug (using bag recording time vs message header time)
- ✅ CLI support with `--start-time` and `--end-time` parameters
- ✅ Example script (`example_data_extraction.py`) with 3 usage patterns
- ✅ Comprehensive testing with multiple time windows (0-10s, 100-110s)

**Verified Extraction Rates:**
- IMU: 1,933-2,021 msgs/10s (target: ~2,016)
- GNSS: 98-100 msgs/10s (target: ~100)
- Top Camera: 260-300 frames/10s (target: ~300)
- Front Camera: 260-300 frames/10s (target: ~300)
- Top Lidar: 75-88 clouds/10s (target: ~80)
- Front Lidar: 77-87 clouds/10s (target: ~80)

**Files Modified:**
- `src/nhai_lidar_iri/extraction/timeseries_extractor.py` - Added time filtering
- `src/nhai_lidar_iri/visualization/rosbag_viewer.py` - Fixed timestamp handling
- `src/nhai_lidar_iri/cli/extract_v2.py` - Added CLI time parameters
- `src/nhai_lidar_iri/cli/view.py` - Added CLI time parameters
- `tests/test_10s_extraction_all_sensors.py` - Comprehensive validation test
- `example_data_extraction.py` - User-friendly example script

---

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

### 1.2 Data Extraction from ROSBags ✅
- [x] Implement rosbag2 reader utility
- [x] Implement message deserializers (PointCloud2, CompressedImage, Image)
- [x] Implement visualization tools for sensor data (live view and save to disk)
- [x] Create CLI commands (`nhai-info`, `nhai-view`)
- [x] Add frame saving functionality (JPG for images, PLY for point clouds)
- [x] Implement time-window extraction (start_time/end_time filtering)
- [x] Extract IMU data to HDF5 with time-window support
- [x] Extract GNSS data to HDF5 with time-window support
- [x] Extract camera images (both top and front) with time filtering
- [x] Extract lidar point clouds (both top and front) with time filtering
- [x] Fix timestamp handling (use bag recording time instead of message header time)
- [x] Create example extraction script (`example_data_extraction.py`)
- [ ] Extract camera calibration info (`/camera1/camera_info`, `/camera2/camera_info`)
- [ ] Add progress tracking with tqdm for batch extraction
- [ ] Implement data validation checks
- [ ] Add extraction metadata (timestamps, frame correspondence)

### 1.3 Sensor Synchronization
**Goal**: Implement soft timestamp synchronization for multi-sensor data alignment

#### 1.3.1 Timestamp Analysis & Index Building
- [ ] Implement `TimestampExtractor` class
  - [ ] Extract all timestamps from rosbag for each sensor
  - [ ] Store timestamps with message indices
  - [ ] Support for all sensor topics (2 lidars, 2 cameras, IMU, GNSS)
- [ ] Implement `SyncAnalyzer` class
  - [ ] Analyze timing patterns per sensor
  - [ ] Calculate average rates (FPS/Hz)
  - [ ] Detect timing jitter and gaps
  - [ ] Identify systematic time offsets between sensors
  - [ ] Generate timing statistics report

#### 1.3.2 Synchronization Index Builders
- [ ] Implement `SensorPairSynchronizer` base class
  - [ ] Nearest neighbor matching algorithm
  - [ ] Configurable time difference threshold
  - [ ] Handle out-of-order messages
  - [ ] Generate sync quality metrics (% matched, avg offset, max offset)
- [ ] Implement `TopPairSynchronizer` (Lidar TOP ↔ Camera1)
  - [ ] Sync `/lidar_128_top/points` with `/camera1/image_raw/compressed`
  - [ ] Build top_sync_index: {lidar_idx: camera_idx, time_diff}
  - [ ] Validate sync quality
- [ ] Implement `FrontPairSynchronizer` (Lidar FRONT ↔ Camera2)
  - [ ] Sync `/lidar_128/points` with `/camera2/image_raw/compressed`
  - [ ] Build front_sync_index: {lidar_idx: camera_idx, time_diff}
  - [ ] Validate sync quality

#### 1.3.3 Cross-Sensor Synchronization (Future)
- [ ] Implement `CrossPairSynchronizer` (TOP ↔ FRONT)
  - [ ] Sync both lidar-camera pairs to common timeline
  - [ ] Build cross_sync_index: {top_idx: front_idx}
  - [ ] Handle tighter timing constraints
  - [ ] Support for multi-sensor tuple extraction
- [ ] Implement `IMUSynchronizer`
  - [ ] Window-based IMU message aggregation
  - [ ] Sync IMU data to lidar timestamps
  - [ ] Support for multiple IMU messages per lidar frame
- [ ] Implement `GNSSSynchronizer`
  - [ ] Sync GNSS fixes to lidar timestamps
  - [ ] Handle lower GNSS rates (~1-10 Hz)

#### 1.3.4 Synchronized Extraction
- [ ] Implement `SynchronizedExtractor` class
  - [ ] Use sync indices for deterministic extraction
  - [ ] Extract TOP pair (lidar + camera)
  - [ ] Extract FRONT pair (lidar + camera)
  - [ ] Extract cross-synced tuples (optional)
  - [ ] Support for partial sensor extraction
  - [ ] Handle missing data gracefully
- [ ] Implement extraction output formats
  - [ ] Organized directory structure per sensor pair
  - [ ] Timestamp-based filename convention
  - [ ] Metadata JSON with sync information
  - [ ] Frame correspondence mapping file

#### 1.3.5 Configuration & CLI
- [ ] Create `SyncConfig` dataclass
  - [ ] Per-pair time difference thresholds
  - [ ] Cross-sync parameters
  - [ ] Sensor inclusion flags (IMU, GNSS)
  - [ ] Reference sensor selection
  - [ ] Interpolation vs nearest neighbor
- [ ] Add `--sync` mode to `nhai-extract` command
  - [ ] Analyze mode: generate sync report only
  - [ ] Extract mode: synchronized extraction
  - [ ] Sync configuration file support (YAML)
  - [ ] Visualization of sync quality

#### 1.3.6 Validation & Reporting
  - [ ] Implement `SyncValidator` class
  - [ ] Validate sync index integrity
  - [ ] Check for temporal consistency
  - [ ] Detect and report outliers
  - [ ] Generate comprehensive sync reports
  - [ ] Per-pair sync statistics
  - [ ] Timing histograms and plots
  - [ ] Gap analysis
  - [ ] Recommendations for threshold tuning
  - [ ] Create sync quality visualization
  - [ ] Timeline plot showing all sensors
  - [ ] Sync offset distribution plots
  - [ ] Gap/dropout visualization

### 1.4 LiDAR-Camera Calibration & Projection Module
**Goal**: Implement calibration loading and LiDAR-to-camera projection pipeline for overlay visualization

#### 1.4.1 Phase A: Calibration Foundation (Priority 1)
- [ ] Implement `IntrinsicExtractor` class (`calibration/intrinsic_extractor.py`)
  - [ ] Extract camera intrinsic parameters from `/camera_info` topics
  - [ ] Parse K matrix (3x3), distortion coefficients, image dimensions
  - [ ] Return structured `CameraIntrinsics` dataclass
  - [ ] Support both `/camera1/camera_info` and `/camera2/camera_info`
- [ ] Implement `ExtrinsicLoader` class (`calibration/extrinsic_loader.py`)
  - [ ] Load and parse `Top_Lidar_Camera_Extrinsics` file
  - [ ] Load and parse `FB_Camera_Lidar_extrinsics` file
  - [ ] Parse 4x4 transformation matrices (lidar → camera)
  - [ ] Parse URDF joint definitions (xyz, rpy)
  - [ ] Validate matrix properties (orthogonality, determinant)
- [ ] Implement `PinholeCamera` class (`calibration/camera_model.py`)
  - [ ] Initialize with intrinsic parameters
  - [ ] Implement 3D to 2D projection (pinhole model)
  - [ ] Handle lens distortion (optional, if needed)
  - [ ] Filter out-of-bounds projections
  - [ ] Return pixel coordinates and validity mask
- [ ] Create unit tests for calibration module
  - [ ] Test intrinsic extraction from sample rosbag
  - [ ] Test extrinsic matrix loading and parsing
  - [ ] Test camera projection with known 3D points
  - [ ] Validate coordinate transformations

#### 1.4.2 Phase B: Projection Pipeline (Priority 2)
- [ ] Implement `LidarProjector` class (`projection/lidar_projector.py`)
  - [ ] Initialize with extrinsics and camera model
  - [ ] Transform LiDAR points from lidar frame to camera frame
  - [ ] Filter points behind camera (Z < 0)
  - [ ] Project 3D points to 2D image plane
  - [ ] Return pixel coordinates, depths, and valid indices
- [ ] Implement `DepthColorizer` class (`projection/depth_colorizer.py`)
  - [ ] Create depth-based color maps (jet, turbo, viridis, hot)
  - [ ] Map depth values to RGB colors
  - [ ] Support configurable depth range (min/max)
  - [ ] Handle outliers and edge cases
- [ ] Implement `OverlayRenderer` class (`projection/overlay_renderer.py`)
  - [ ] Render colored points on camera images
  - [ ] Support multiple rendering modes (scatter, dense, side-by-side)
  - [ ] Configurable point size and opacity
  - [ ] Handle overlapping points (z-buffering)
- [ ] Create unit tests for projection pipeline
  - [ ] Test LiDAR-to-camera transformation
  - [ ] Test depth colorization schemes
  - [x] Test overlay rendering on sample images

#### 1.4.3 Phase C: Visualization & CLI (Priority 3) ✅ **COMPLETED**
- [x] Enhance `OverlayViewer` class (`visualization/overlay_viewer.py`)
  - [x] Interactive overlay visualization
  - [x] Frame navigation (next/prev)
  - [x] Toggle overlay on/off
  - [x] Change color schemes dynamically
  - [x] Adjust point size
  - [x] Save current frame
- [x] Implement `BatchOverlayGenerator` class
  - [x] Generate overlays for entire rosbag or time range
  - [x] Organized output directory structure
  - [x] Support both TOP and FRONT sensor pairs
  - [x] Progress tracking with metadata
- [x] Create `nhai-overlay` CLI command (`cli/overlay.py`)
  - [x] `view` mode: Interactive visualization
  - [x] `generate` mode: Batch overlay generation
  - [x] `validate` mode: Calibration validation
  - [x] Support `--sensor {top,front}` selection
  - [x] Support time range filtering
- [x] Create example overlay script
  - [x] Simple usage examples
  - [x] Different color schemes
  - [x] Batch processing demo

**Phase C Summary:**
- Created `OverlayViewer` with interactive controls and keyboard navigation
- Created `BatchOverlayGenerator` for batch processing with metadata export
- Created `nhai-overlay` CLI with view/generate/validate modes
- Created `example_overlay.py` with 3 usage examples
- All 63 tests passing (1 skipped requiring rosbag data)

#### 1.4.4 Phase D: Advanced Features (Priority 4 - Future)
- [ ] Implement segmentation-aware overlay rendering
  - [ ] Color-code ground vs non-ground points
  - [ ] Multiple segmentation class support
- [ ] Implement video generation from overlay frames
  - [ ] Stitch frames into MP4 video
  - [ ] Add timestamp overlay
  - [ ] Side-by-side layout option
- [ ] Implement projection quality metrics
  - [ ] Coverage percentage calculation
  - [ ] Depth distribution histograms
  - [ ] Edge alignment validation tools
- [ ] Add calibration validation tools
  - [ ] Visual inspection helpers
  - [ ] Checkerboard detection (if available)
  - [ ] Reprojection error computation

### 1.5 Ground Segmentation Algorithm
- [ ] Implement RANSAC-based plane fitting for ground detection
- [ ] Implement iterative ground plane refinement
- [ ] Add configurable parameters (distance threshold, angle threshold)
- [ ] Filter out non-ground points (vehicles, pedestrians, buildings)
- [ ] Extract road surface points from Lidar data
- [ ] Handle multi-lane scenarios
- [ ] Optimize performance for 128-channel Lidar data
- [ ] Consider alternative: Patchwork++ algorithm
- [ ] Consider alternative: Cloth Simulation Filter (CSF)

### 1.6 Validation & Visualization
- [ ] Project Lidar points onto camera images using extrinsics
- [ ] Implement color-coding for ground vs non-ground points
- [ ] Create visualization overlays (Lidar on camera image)
- [ ] Generate side-by-side comparison views
- [ ] Save validation images
- [ ] Create validation video sequences
- [ ] Add 3D visualization with Open3D
- [ ] Generate validation reports with metrics

### 1.7 CLI Implementation ✅ (Partial)
- [x] Implement `nhai-info` command for rosbag metadata
  - [x] Display available topics
  - [x] Show message counts per topic
  - [x] Display recording duration
  - [x] Show timestamp ranges
  - [x] List sensor configurations detected
- [x] Implement `nhai-view` command for interactive visualization
  - [x] View camera images with controls
  - [x] View lidar point clouds with Open3D
  - [x] Add time range filtering (--start-time, --end-time)
  - [x] Add frame skipping options (--skip-frames)
  - [x] Add save-to-disk functionality
- [x] Implement `nhai-extract` command for batch extraction
  - [x] Add time range filtering (--start-time, --end-time)
  - [x] Add output directory specification
  - [x] Extract IMU/GNSS to HDF5 format
  - [x] Extract cameras to JPEG format
  - [x] Extract lidars to PLY format
- [x] Add comprehensive help messages
- [x] Add logging configuration options
- [x] Create example usage documentation (`example_data_extraction.py`)
- [ ] Add topic selection options (currently hardcoded)
- [ ] Add format options (PCD, NPY as alternatives)
- [ ] Add dry-run mode
- [ ] Add progress tracking with tqdm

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
