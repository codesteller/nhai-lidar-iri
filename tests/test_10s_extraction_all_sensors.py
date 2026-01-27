#!/usr/bin/env python3
"""
Test script for extracting 10 seconds of data from ALL sensors.
Tests time-window extraction for IMU, GNSS, cameras, and lidars.
"""

import logging
from pathlib import Path
import h5py

from nhai_lidar_iri.extraction.timeseries_extractor import extract_timeseries_data
from nhai_lidar_iri.visualization.rosbag_viewer import ROSBagViewer

# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)

def test_10s_extraction_all_sensors():
    """
    Extract 10 seconds (100-110s) of ALL sensor data:
    - IMU: Expected ~2,016 messages (201.6 Hz × 10s)
    - GNSS: Expected ~100 messages (10 Hz × 10s)
    - Top Camera: Expected ~300 frames (30 Hz × 10s)
    - Front Camera: Expected ~300 frames (30 Hz × 10s)
    - Top Lidar: Expected ~80 point clouds (8 Hz × 10s)
    - Front Lidar: Expected ~80 point clouds (8 Hz × 10s)
    """
    
    # Configuration
    BAG_PATH = Path("NHAI_rosbags/rosbag2_2026_01_14-14_51_24")
    OUTPUT_DIR = Path("data/rosbag2_2026_01_14-14_51_24_ext")
    START_TIME = 100.0  # Start at 100 seconds
    END_TIME = 110.0    # End at 110 seconds (10 second window)
    
    # Topic names
    IMU_TOPIC = "/imu/data"
    GNSS_TOPIC = "/gnss/fix"
    TOP_CAMERA = "/camera1/image_raw/compressed"
    FRONT_CAMERA = "/camera2/image_raw/compressed"
    TOP_LIDAR = "/lidar_128_top/points"
    FRONT_LIDAR = "/lidar_128/points"
    
    logger.info("="*80)
    logger.info("10-SECOND ALL-SENSOR EXTRACTION TEST")
    logger.info("="*80)
    logger.info(f"Rosbag: {BAG_PATH}")
    logger.info(f"Output: {OUTPUT_DIR}")
    logger.info(f"Time Window: {START_TIME}s to {END_TIME}s (duration: {END_TIME - START_TIME}s)")
    logger.info("")
    
    # ========================================================================
    # PHASE 1: Extract IMU and GNSS to HDF5
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 1: Extracting IMU and GNSS data to HDF5")
    logger.info("-"*80)
    
    hdf5_file = OUTPUT_DIR / "timeseries_data.h5"
    
    extract_timeseries_data(
        bag_path=str(BAG_PATH),
        output_path=hdf5_file,
        imu_topic=IMU_TOPIC,
        gnss_topic=GNSS_TOPIC,
        start_time=START_TIME,
        end_time=END_TIME
    )
    
    # Validate HDF5 output
    if hdf5_file.exists():
        with h5py.File(hdf5_file, 'r') as f:
            imu_count = len(f['imu/timestamps'])
            gnss_count = len(f['gnss/timestamps'])
            logger.info(f"✅ IMU extracted: {imu_count} messages (expected ~2,016)")
            logger.info(f"✅ GNSS extracted: {gnss_count} messages (expected ~100)")
    else:
        logger.error("❌ HDF5 file not found!")
    
    logger.info("")
    
    # ========================================================================
    # PHASE 2: Extract Top Camera Frames
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 2: Extracting Top Camera frames")
    logger.info("-"*80)
    
    viewer = ROSBagViewer(BAG_PATH)
    top_camera_dir = OUTPUT_DIR / "top_camera"
    
    viewer.view_camera(
        topic=TOP_CAMERA,
        skip_frames=0,
        save_dir=top_camera_dir,
        start_time=START_TIME,
        end_time=END_TIME
    )
    
    # Validate output
    if top_camera_dir.exists():
        frame_count = len(list(top_camera_dir.glob("*.jpg")))
        logger.info(f"✅ Top camera extracted: {frame_count} frames (expected ~300)")
    else:
        logger.error("❌ Top camera directory not found!")
    
    logger.info("")
    
    # ========================================================================
    # PHASE 3: Extract Front Camera Frames
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 3: Extracting Front Camera frames")
    logger.info("-"*80)
    
    front_camera_dir = OUTPUT_DIR / "front_camera"
    
    viewer.view_camera(
        topic=FRONT_CAMERA,
        skip_frames=0,
        save_dir=front_camera_dir,
        start_time=START_TIME,
        end_time=END_TIME
    )
    
    # Validate output
    if front_camera_dir.exists():
        frame_count = len(list(front_camera_dir.glob("*.jpg")))
        logger.info(f"✅ Front camera extracted: {frame_count} frames (expected ~300)")
    else:
        logger.error("❌ Front camera directory not found!")
    
    logger.info("")
    
    # ========================================================================
    # PHASE 4: Extract Top Lidar Point Clouds
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 4: Extracting Top Lidar point clouds")
    logger.info("-"*80)
    
    top_lidar_dir = OUTPUT_DIR / "top_lidar"
    
    viewer.view_pointcloud(
        topic=TOP_LIDAR,
        skip_frames=0,
        save_dir=top_lidar_dir,
        start_time=START_TIME,
        end_time=END_TIME
    )
    
    # Validate output
    if top_lidar_dir.exists():
        ply_files = list(top_lidar_dir.glob("*.ply"))
        logger.info(f"✅ Top lidar extracted: {len(ply_files)} point clouds (expected ~80)")
    else:
        logger.error(f"❌ Top lidar directory not created: {top_lidar_dir}")
        return False
    
    logger.info("")
    
    # ========================================================================
    # PHASE 5: Extract Front Lidar Point Clouds
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 5: Extracting Front Lidar point clouds")
    logger.info("-"*80)
    
    front_lidar_dir = OUTPUT_DIR / "front_lidar"
    
    viewer.view_pointcloud(
        topic=FRONT_LIDAR,
        skip_frames=0,
        save_dir=front_lidar_dir,
        start_time=START_TIME,
        end_time=END_TIME
    )
    
    # Validate output
    if front_lidar_dir.exists():
        ply_files = list(front_lidar_dir.glob("*.ply"))
        logger.info(f"✅ Front lidar extracted: {len(ply_files)} point clouds (expected ~80)")
    else:
        logger.error(f"❌ Front lidar directory not created: {front_lidar_dir}")
        return False
    
    logger.info("")
    
    # ========================================================================
    # PHASE 6: Summary and Validation
    # ========================================================================
    logger.info("="*80)
    logger.info("ALL-SENSOR EXTRACTION SUMMARY")
    logger.info("="*80)
    
    # Count extracted data from all sensors
    imu_count = 0
    gnss_count = 0
    if hdf5_file.exists():
        with h5py.File(hdf5_file, 'r') as f:
            imu_count = len(f['imu/timestamps'])
            gnss_count = len(f['gnss/timestamps'])
    
    top_camera_count = len(list((OUTPUT_DIR / "top_camera").glob("*.jpg"))) if (OUTPUT_DIR / "top_camera").exists() else 0
    front_camera_count = len(list((OUTPUT_DIR / "front_camera").glob("*.jpg"))) if (OUTPUT_DIR / "front_camera").exists() else 0
    top_lidar_count = len(list((OUTPUT_DIR / "top_lidar").glob("*.ply"))) if (OUTPUT_DIR / "top_lidar").exists() else 0
    front_lidar_count = len(list((OUTPUT_DIR / "front_lidar").glob("*.ply"))) if (OUTPUT_DIR / "front_lidar").exists() else 0
    
    logger.info(f"Time Window: {START_TIME}s - {END_TIME}s ({END_TIME - START_TIME} seconds)")
    logger.info("")
    logger.info("Extracted Data:")
    logger.info(f"  IMU:          {imu_count:>5} messages (expected ~2,016 at 201.6 Hz)")
    logger.info(f"  GNSS:         {gnss_count:>5} messages (expected ~100 at 10 Hz)")
    logger.info(f"  Top Camera:   {top_camera_count:>5} frames   (expected ~300 at 30 Hz)")
    logger.info(f"  Front Camera: {front_camera_count:>5} frames   (expected ~300 at 30 Hz)")
    logger.info(f"  Top Lidar:    {top_lidar_count:>5} clouds   (expected ~80 at 8 Hz)")
    logger.info(f"  Front Lidar:  {front_lidar_count:>5} clouds   (expected ~80 at 8 Hz)")
    logger.info("")
    
    # Calculate total data size
    if OUTPUT_DIR.exists():
        total_size = sum(
            f.stat().st_size for f in OUTPUT_DIR.rglob("*") if f.is_file()
        )
        logger.info(f"Total Size: {total_size / 1024 / 1024:.1f} MB")
    else:
        logger.info("Total Size: 0 MB (no data extracted)")
    logger.info("")
    
    # Validation checks
    all_passed = True
    
    # IMU should be ~2,016 ± 20%
    if not (1600 < imu_count < 2400):
        logger.warning(f"⚠️  IMU count {imu_count} outside expected range [1600, 2400]")
        all_passed = False
    
    # GNSS should be ~100 ± 20%
    if not (80 < gnss_count < 120):
        logger.warning(f"⚠️  GNSS count {gnss_count} outside expected range [80, 120]")
        all_passed = False
    
    # Cameras should be ~300 ± 20%
    if not (240 < top_camera_count < 360):
        logger.warning(f"⚠️  Top camera count {top_camera_count} outside expected range [240, 360]")
        all_passed = False
    
    if not (240 < front_camera_count < 360):
        logger.warning(f"⚠️  Front camera count {front_camera_count} outside expected range [240, 360]")
        all_passed = False
    
    # Lidars should be ~80 ± 20%
    if not (64 < top_lidar_count < 96):
        logger.warning(f"⚠️  Top lidar count {top_lidar_count} outside expected range [64, 96]")
        all_passed = False
    
    if not (64 < front_lidar_count < 96):
        logger.warning(f"⚠️  Front lidar count {front_lidar_count} outside expected range [64, 96]")
        all_passed = False
    
    if all_passed:
        logger.info("✅ All sensor data counts within expected ranges!")
    else:
        logger.warning("⚠️  Some sensor counts outside expected ranges (see warnings above)")
    
    logger.info("="*80)
    logger.info("TEST COMPLETE")
    logger.info("="*80)
    
    return all_passed


if __name__ == "__main__":
    try:
        success = test_10s_extraction_all_sensors()
        exit(0 if success else 1)
    except Exception as e:
        logger.exception(f"Test failed with exception: {e}")
        exit(1)
