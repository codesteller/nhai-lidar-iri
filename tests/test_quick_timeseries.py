#!/usr/bin/env python3
"""Quick test of timeseries extraction with limited messages."""

import sys
from pathlib import Path
import h5py
import logging

from nhai_lidar_iri.extraction.timeseries_extractor import (
    IMUExtractor,
    GNSSExtractor,
)

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

# Test parameters
ROSBAG_PATH = "NHAI_rosbags/rosbag2_2026_01_14-14_51_24"
OUTPUT_PATH = "data/test_timeseries.h5"
MAX_MESSAGES = 100  # Only extract first 100 messages of each type

def main():
    """Test extraction with limited messages."""
    logger.info("Starting limited extraction test")
    
    output_path = Path(OUTPUT_PATH)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    # Remove existing file
    if output_path.exists():
        output_path.unlink()
        logger.info(f"Removed existing file: {output_path}")
    
    with h5py.File(output_path, 'w') as f:
        # Add global metadata
        f.attrs['bag_path'] = ROSBAG_PATH
        f.attrs['test_mode'] = True
        f.attrs['max_messages'] = MAX_MESSAGES
        
        # Test IMU extraction (limited)
        logger.info(f"Extracting first {MAX_MESSAGES} IMU messages...")
        imu_extractor = IMUExtractor(ROSBAG_PATH, "/imu/data")
        imu_group = f.create_group('imu')
        
        # Override extract to limit messages
        from nhai_lidar_iri.extraction.message_reader import (
            deserialize_ros_message,
            get_message_timestamp,
        )
        
        timestamps = []
        orientations = []
        angular_velocities = []
        linear_accelerations = []
        
        with imu_extractor.reader as reader:
            reader.open()
            topic_info = reader.get_topic_info("/imu/data")
            
            count = 0
            while reader._reader.has_next() and count < MAX_MESSAGES:
                topic_name, data, timestamp = reader._reader.read_next()
                
                if topic_name != "/imu/data":
                    continue
                
                try:
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    _, timestamp_sec = get_message_timestamp(msg)
                    
                    timestamps.append(timestamp_sec)
                    orientations.append([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w])
                    angular_velocities.append([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
                    linear_accelerations.append([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
                    
                    count += 1
                except Exception as e:
                    logger.warning(f"Skipping message {count}: {e}")
                    continue
        
        import numpy as np
        imu_group.create_dataset('timestamps', data=np.array(timestamps, dtype=np.float64))
        imu_group.create_dataset('orientation', data=np.array(orientations, dtype=np.float32))
        imu_group.create_dataset('angular_velocity', data=np.array(angular_velocities, dtype=np.float32))
        imu_group.create_dataset('linear_acceleration', data=np.array(linear_accelerations, dtype=np.float32))
        imu_group.attrs['count'] = count
        
        logger.info(f"✅ Extracted {count} IMU messages")
        
        # Test GNSS extraction (limited)
        logger.info(f"Extracting first {MAX_MESSAGES} GNSS messages...")
        gnss_extractor = GNSSExtractor(ROSBAG_PATH, "/gnss/fix")
        gnss_group = f.create_group('gnss')
        
        timestamps = []
        latitudes = []
        longitudes = []
        altitudes = []
        
        with gnss_extractor.reader as reader:
            reader.open()
            topic_info = reader.get_topic_info("/gnss/fix")
            
            count = 0
            while reader._reader.has_next() and count < MAX_MESSAGES:
                topic_name, data, timestamp = reader._reader.read_next()
                
                if topic_name != "/gnss/fix":
                    continue
                
                try:
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    _, timestamp_sec = get_message_timestamp(msg)
                    
                    timestamps.append(timestamp_sec)
                    latitudes.append(msg.latitude)
                    longitudes.append(msg.longitude)
                    altitudes.append(msg.altitude)
                    
                    count += 1
                except Exception as e:
                    logger.warning(f"Skipping message {count}: {e}")
                    continue
        
        gnss_group.create_dataset('timestamps', data=np.array(timestamps, dtype=np.float64))
        gnss_group.create_dataset('latitude', data=np.array(latitudes, dtype=np.float64))
        gnss_group.create_dataset('longitude', data=np.array(longitudes, dtype=np.float64))
        gnss_group.create_dataset('altitude', data=np.array(altitudes, dtype=np.float64))
        gnss_group.attrs['count'] = count
        
        logger.info(f"✅ Extracted {count} GNSS messages")
    
    # Verify output
    logger.info(f"\n{'='*60}")
    logger.info(f"Testing HDF5 output: {output_path}")
    logger.info(f"{'='*60}")
    
    with h5py.File(output_path, 'r') as f:
        logger.info(f"Groups: {list(f.keys())}")
        
        if 'imu' in f:
            imu = f['imu']
            logger.info(f"IMU datasets: {list(imu.keys())}")
            logger.info(f"IMU count: {imu.attrs['count']}")
            logger.info(f"IMU timestamps shape: {imu['timestamps'].shape}")
        
        if 'gnss' in f:
            gnss = f['gnss']
            logger.info(f"GNSS datasets: {list(gnss.keys())}")
            logger.info(f"GNSS count: {gnss.attrs['count']}")
            logger.info(f"GNSS timestamps shape: {gnss['timestamps'].shape}")
    
    logger.info(f"{'='*60}")
    logger.info(f"✅ Test extraction complete: {output_path}")
    logger.info(f"File size: {output_path.stat().st_size / 1024:.2f} KB")
    logger.info(f"{'='*60}")

if __name__ == "__main__":
    main()
