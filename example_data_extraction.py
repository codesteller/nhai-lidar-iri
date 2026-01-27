#!/usr/bin/env python3
"""
Example script for extracting sensor data from ROS2 bag files.

This script demonstrates how to extract:
1. Time-series data (IMU, GNSS) to HDF5 files
2. Camera images to JPEG files
3. LiDAR point clouds to PLY files

You can specify a time window to extract only a portion of the data.
"""

import logging
from pathlib import Path

from nhai_lidar_iri.extraction.timeseries_extractor import extract_timeseries_data
from nhai_lidar_iri.visualization.rosbag_viewer import ROSBagViewer

# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)


def extract_sensor_data(
    bag_path: str,
    output_dir: str,
    start_time: float = None,
    end_time: float = None,
    skip_frames: int = 0
):
    """
    Extract all sensor data from a rosbag.
    
    Args:
        bag_path: Path to the rosbag directory
        output_dir: Directory where extracted data will be saved
        start_time: Start time in seconds from bag start (None = from beginning)
        end_time: End time in seconds from bag start (None = until end)
        skip_frames: Number of frames to skip for cameras/lidars (0 = extract all)
    """
    
    bag_path = Path(bag_path)
    output_dir = Path(output_dir)
    
    # Topic names (update these based on your rosbag)
    IMU_TOPIC = "/imu/data"
    GNSS_TOPIC = "/gnss/fix"
    TOP_CAMERA = "/camera1/image_raw/compressed"
    FRONT_CAMERA = "/camera2/image_raw/compressed"
    TOP_LIDAR = "/lidar_128_top/points"
    FRONT_LIDAR = "/lidar_128/points"
    
    logger.info("="*80)
    logger.info("SENSOR DATA EXTRACTION")
    logger.info("="*80)
    logger.info(f"Rosbag: {bag_path}")
    logger.info(f"Output: {output_dir}")
    
    if start_time is not None or end_time is not None:
        logger.info(f"Time Window: {start_time or 0}s to {end_time or 'end'}s")
    else:
        logger.info("Time Window: Full rosbag")
    
    if skip_frames > 0:
        logger.info(f"Extracting every {skip_frames + 1}th frame for cameras/lidars")
    
    logger.info("")
    
    # ========================================================================
    # PHASE 1: Extract Time-Series Data (IMU & GNSS) to HDF5
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 1: Extracting IMU and GNSS data to HDF5")
    logger.info("-"*80)
    
    extract_timeseries_data(
        bag_path=str(bag_path),
        output_path=output_dir,
        imu_topic=IMU_TOPIC,
        gnss_topic=GNSS_TOPIC,
        start_time=start_time,
        end_time=end_time
    )
    
    logger.info("✅ Time-series data extracted")
    logger.info("")
    
    # ========================================================================
    # PHASE 2: Extract Camera Images
    # ========================================================================
    viewer = ROSBagViewer(bag_path)
    
    logger.info("-"*80)
    logger.info("PHASE 2: Extracting Top Camera frames")
    logger.info("-"*80)
    
    top_camera_dir = output_dir / "top_camera"
    viewer.view_camera(
        topic=TOP_CAMERA,
        skip_frames=skip_frames,
        save_dir=top_camera_dir,
        start_time=start_time,
        end_time=end_time
    )
    
    logger.info("✅ Top camera frames extracted")
    logger.info("")
    
    logger.info("-"*80)
    logger.info("PHASE 3: Extracting Front Camera frames")
    logger.info("-"*80)
    
    front_camera_dir = output_dir / "front_camera"
    viewer.view_camera(
        topic=FRONT_CAMERA,
        skip_frames=skip_frames,
        save_dir=front_camera_dir,
        start_time=start_time,
        end_time=end_time
    )
    
    logger.info("✅ Front camera frames extracted")
    logger.info("")
    
    # ========================================================================
    # PHASE 3: Extract LiDAR Point Clouds
    # ========================================================================
    logger.info("-"*80)
    logger.info("PHASE 4: Extracting Top LiDAR point clouds")
    logger.info("-"*80)
    
    top_lidar_dir = output_dir / "top_lidar"
    viewer.view_pointcloud(
        topic=TOP_LIDAR,
        skip_frames=skip_frames,
        save_dir=top_lidar_dir,
        start_time=start_time,
        end_time=end_time
    )
    
    logger.info("✅ Top lidar point clouds extracted")
    logger.info("")
    
    logger.info("-"*80)
    logger.info("PHASE 5: Extracting Front LiDAR point clouds")
    logger.info("-"*80)
    
    front_lidar_dir = output_dir / "front_lidar"
    viewer.view_pointcloud(
        topic=FRONT_LIDAR,
        skip_frames=skip_frames,
        save_dir=front_lidar_dir,
        start_time=start_time,
        end_time=end_time
    )
    
    logger.info("✅ Front lidar point clouds extracted")
    logger.info("")
    
    # ========================================================================
    # Summary
    # ========================================================================
    logger.info("="*80)
    logger.info("EXTRACTION COMPLETE")
    logger.info("="*80)
    
    # Calculate total data size
    if output_dir.exists():
        total_size = sum(
            f.stat().st_size for f in output_dir.rglob("*") if f.is_file()
        )
        logger.info(f"Total Size: {total_size / 1024 / 1024:.1f} MB")
        logger.info(f"Output Location: {output_dir.absolute()}")
    
    logger.info("="*80)


if __name__ == "__main__":
    # ========================================================================
    # EXAMPLE USAGE
    # ========================================================================
    
    # Path to your rosbag
    BAG_PATH = "NHAI_rosbags/rosbag2_2026_01_14-14_51_24"
    
    # Output directory for extracted data
    OUTPUT_DIR = "data/extracted_data"
    
    # ========================================================================
    # OPTION 1: Extract full rosbag (all data)
    # ========================================================================
    # extract_sensor_data(
    #     bag_path=BAG_PATH,
    #     output_dir=OUTPUT_DIR,
    #     skip_frames=0  # Extract all frames (0 = no skipping)
    # )
    
    # ========================================================================
    # OPTION 2: Extract specific time window (e.g., 10 seconds from 100-110s)
    # ========================================================================
    extract_sensor_data(
        bag_path=BAG_PATH,
        output_dir=OUTPUT_DIR,
        start_time=0.0,    # Start at 0 seconds
        end_time=10.0,      # End at 10 seconds
        skip_frames=0       # Extract all frames
    )
    
    # ========================================================================
    # OPTION 3: Extract with frame skipping (faster, less storage)
    # ========================================================================
    # extract_sensor_data(
    #     bag_path=BAG_PATH,
    #     output_dir=OUTPUT_DIR,
    #     start_time=0.0,
    #     end_time=60.0,     # First minute
    #     skip_frames=2      # Extract every 3rd frame (skip 2)
    # )
