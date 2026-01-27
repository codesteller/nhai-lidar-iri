"""
Time-series data extraction from ROSBags.

This module provides extractors for time-series sensor data (IMU, GNSS)
that are stored in HDF5 format for efficient storage and retrieval.
"""

import logging
from pathlib import Path
from typing import Optional, Dict, Any
import numpy as np

try:
    import h5py
    HAS_HDF5 = True
except ImportError:
    HAS_HDF5 = False

from nhai_lidar_iri.extraction import ROSBagReader
from nhai_lidar_iri.extraction.message_reader import (
    deserialize_ros_message,
    get_message_timestamp,
)

logger = logging.getLogger(__name__)


class IMUExtractor:
    """
    Extract IMU data from ROSBag and save to HDF5.
    
    Extracts orientation (quaternion), angular velocity, and linear acceleration
    from sensor_msgs/msg/Imu messages.
    """
    
    def __init__(self, bag_path: str, topic: str = "/imu/data", 
                 start_time: Optional[float] = None, end_time: Optional[float] = None):
        """
        Initialize IMU extractor.
        
        Args:
            bag_path: Path to ROSBag
            topic: IMU topic name (default: /imu/data)
            start_time: Start time in seconds from bag start (None = from beginning)
            end_time: End time in seconds from bag start (None = until end)
        """
        if not HAS_HDF5:
            raise ImportError("h5py is required for HDF5 extraction. Install with: pip install h5py")
        
        self.bag_path = Path(bag_path)
        self.topic = topic
        self.start_time = start_time
        self.end_time = end_time
        self.reader = ROSBagReader(str(self.bag_path))
        
        logger.info(f"Initialized IMUExtractor for: {self.bag_path}")
        if start_time is not None or end_time is not None:
            logger.info(f"Time window: {start_time or 0:.2f}s to {end_time or 'end'}s")
    
    def extract_to_hdf5(self, h5_group: h5py.Group) -> Dict[str, Any]:
        """
        Extract IMU data and write to HDF5 group.
        
        Args:
            h5_group: HDF5 group to write data to (e.g., file['/imu'])
            
        Returns:
            Dictionary with extraction statistics
        """
        logger.info(f"Extracting IMU data from topic: {self.topic}")
        
        # Collect all IMU data
        timestamps = []
        orientations = []  # quaternion (x, y, z, w)
        angular_velocities = []  # (x, y, z)
        linear_accelerations = []  # (x, y, z)
        
        with self.reader as reader:
            reader.open()
            
            # Get topic info
            topic_info = reader.get_topic_info(self.topic)
            if topic_info is None:
                raise ValueError(f"Topic not found: {self.topic}")
            
            logger.info(f"Found {topic_info.msg_count} IMU messages")
            
            # Get bag start time for relative time filtering
            bag_info = reader.get_bag_info()
            bag_start_time = bag_info.start_time_sec
            
            # Calculate absolute time bounds
            time_min = bag_start_time + (self.start_time or 0)
            time_max = bag_start_time + (self.end_time if self.end_time is not None else float('inf'))
            
            if self.start_time is not None or self.end_time is not None:
                logger.info(f"Filtering messages between {time_min:.2f}s and {time_max:.2f}s (absolute time)")
            
            # Read all messages
            message_count = 0
            skipped_before = 0
            skipped_after = 0
            
            while reader._reader.has_next():
                topic_name, data, timestamp = reader._reader.read_next()
                
                if topic_name != self.topic:
                    continue
                
                try:
                    # Deserialize IMU message
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    
                    # Get timestamp
                    _, timestamp_sec = get_message_timestamp(msg)
                    
                    # Apply time window filter
                    if timestamp_sec < time_min:
                        skipped_before += 1
                        continue
                    if timestamp_sec > time_max:
                        skipped_after += 1
                        break  # Messages are time-ordered, so we can stop
                    
                    timestamps.append(timestamp_sec)
                    
                    # Extract orientation (quaternion)
                    orientations.append([
                        msg.orientation.x,
                        msg.orientation.y,
                        msg.orientation.z,
                        msg.orientation.w,
                    ])
                    
                    # Extract angular velocity
                    angular_velocities.append([
                        msg.angular_velocity.x,
                        msg.angular_velocity.y,
                        msg.angular_velocity.z,
                    ])
                    
                    # Extract linear acceleration
                    linear_accelerations.append([
                        msg.linear_acceleration.x,
                        msg.linear_acceleration.y,
                        msg.linear_acceleration.z,
                    ])
                    
                    message_count += 1
                    
                    if message_count % 1000 == 0:
                        logger.info(f"Processed {message_count} IMU messages...")
                
                except Exception as e:
                    logger.error(f"Error processing IMU message {message_count}: {e}")
                    continue
        
        # Convert to numpy arrays
        timestamps = np.array(timestamps, dtype=np.float64)
        orientations = np.array(orientations, dtype=np.float32)
        angular_velocities = np.array(angular_velocities, dtype=np.float32)
        linear_accelerations = np.array(linear_accelerations, dtype=np.float32)
        
        # Write to HDF5
        h5_group.create_dataset('timestamps', data=timestamps, compression='gzip')
        h5_group.create_dataset('orientation', data=orientations, compression='gzip')
        h5_group.create_dataset('angular_velocity', data=angular_velocities, compression='gzip')
        h5_group.create_dataset('linear_acceleration', data=linear_accelerations, compression='gzip')
        
        # Add metadata
        h5_group.attrs['topic'] = self.topic
        h5_group.attrs['message_type'] = topic_info.msg_type
        h5_group.attrs['count'] = message_count
        h5_group.attrs['duration_sec'] = float(timestamps[-1] - timestamps[0]) if len(timestamps) > 0 else 0.0
        h5_group.attrs['rate_hz'] = message_count / (timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0.0
        h5_group.attrs['start_time'] = self.start_time if self.start_time is not None else 0.0
        h5_group.attrs['end_time'] = self.end_time if self.end_time is not None else bag_info.duration_sec
        
        if skipped_before > 0 or skipped_after > 0:
            logger.info(f"Skipped {skipped_before} messages before window, {skipped_after} after window")
        logger.info(f"Extracted {message_count} IMU messages to HDF5")
        
        return {
            'count': message_count,
            'duration_sec': float(h5_group.attrs['duration_sec']),
            'rate_hz': float(h5_group.attrs['rate_hz']),
        }


class GNSSExtractor:
    """
    Extract GNSS data from ROSBag and save to HDF5.
    
    Extracts position (lat, lon, alt) and covariance from
    sensor_msgs/msg/NavSatFix messages.
    """
    
    def __init__(self, bag_path: str, topic: str = "/gnss/fix",
                 start_time: Optional[float] = None, end_time: Optional[float] = None):
        """
        Initialize GNSS extractor.
        
        Args:
            bag_path: Path to ROSBag
            topic: GNSS topic name (default: /gnss/fix)
            start_time: Start time in seconds from bag start (None = from beginning)
            end_time: End time in seconds from bag start (None = until end)
        """
        if not HAS_HDF5:
            raise ImportError("h5py is required for HDF5 extraction. Install with: pip install h5py")
        
        self.bag_path = Path(bag_path)
        self.topic = topic
        self.start_time = start_time
        self.end_time = end_time
        self.reader = ROSBagReader(str(self.bag_path))
        
        logger.info(f"Initialized GNSSExtractor for: {self.bag_path}")
        if start_time is not None or end_time is not None:
            logger.info(f"Time window: {start_time or 0:.2f}s to {end_time or 'end'}s")
    
    def extract_to_hdf5(self, h5_group: h5py.Group) -> Dict[str, Any]:
        """
        Extract GNSS data and write to HDF5 group.
        
        Args:
            h5_group: HDF5 group to write data to (e.g., file['/gnss'])
            
        Returns:
            Dictionary with extraction statistics
        """
        logger.info(f"Extracting GNSS data from topic: {self.topic}")
        
        # Collect all GNSS data
        timestamps = []
        latitudes = []
        longitudes = []
        altitudes = []
        position_covariances = []  # 3x3 covariance matrix flattened to 9 elements
        statuses = []
        
        with self.reader as reader:
            reader.open()
            
            # Get topic info
            topic_info = reader.get_topic_info(self.topic)
            if topic_info is None:
                raise ValueError(f"Topic not found: {self.topic}")
            
            logger.info(f"Found {topic_info.msg_count} GNSS messages")
            
            # Get bag start time for relative time filtering
            bag_info = reader.get_bag_info()
            bag_start_time = bag_info.start_time_sec
            
            # Calculate absolute time bounds
            time_min = bag_start_time + (self.start_time or 0)
            time_max = bag_start_time + (self.end_time if self.end_time is not None else float('inf'))
            
            if self.start_time is not None or self.end_time is not None:
                logger.info(f"Filtering messages between {time_min:.2f}s and {time_max:.2f}s (absolute time)")
            
            # Read all messages
            message_count = 0
            skipped_before = 0
            skipped_after = 0
            
            while reader._reader.has_next():
                topic_name, data, timestamp = reader._reader.read_next()
                
                if topic_name != self.topic:
                    continue
                
                try:
                    # Deserialize GNSS message
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    
                    # Get timestamp
                    _, timestamp_sec = get_message_timestamp(msg)
                    
                    # Apply time window filter
                    if timestamp_sec < time_min:
                        skipped_before += 1
                        continue
                    if timestamp_sec > time_max:
                        skipped_after += 1
                        break  # Messages are time-ordered, so we can stop
                    
                    timestamps.append(timestamp_sec)
                    
                    # Extract position
                    latitudes.append(msg.latitude)
                    longitudes.append(msg.longitude)
                    altitudes.append(msg.altitude)
                    
                    # Extract covariance (9 elements)
                    position_covariances.append(list(msg.position_covariance))
                    
                    # Extract status
                    statuses.append(msg.status.status)
                    
                    message_count += 1
                    
                    if message_count % 100 == 0:
                        logger.info(f"Processed {message_count} GNSS messages...")
                
                except Exception as e:
                    logger.error(f"Error processing GNSS message {message_count}: {e}")
                    continue
        
        # Convert to numpy arrays
        timestamps = np.array(timestamps, dtype=np.float64)
        latitudes = np.array(latitudes, dtype=np.float64)
        longitudes = np.array(longitudes, dtype=np.float64)
        altitudes = np.array(altitudes, dtype=np.float64)
        position_covariances = np.array(position_covariances, dtype=np.float32)
        statuses = np.array(statuses, dtype=np.int8)
        
        # Write to HDF5
        h5_group.create_dataset('timestamps', data=timestamps, compression='gzip')
        h5_group.create_dataset('latitude', data=latitudes, compression='gzip')
        h5_group.create_dataset('longitude', data=longitudes, compression='gzip')
        h5_group.create_dataset('altitude', data=altitudes, compression='gzip')
        h5_group.create_dataset('position_covariance', data=position_covariances, compression='gzip')
        h5_group.create_dataset('status', data=statuses, compression='gzip')
        
        # Add metadata
        h5_group.attrs['topic'] = self.topic
        h5_group.attrs['message_type'] = topic_info.msg_type
        h5_group.attrs['count'] = message_count
        h5_group.attrs['duration_sec'] = float(timestamps[-1] - timestamps[0]) if len(timestamps) > 0 else 0.0
        h5_group.attrs['rate_hz'] = message_count / (timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0.0
        h5_group.attrs['start_time'] = self.start_time if self.start_time is not None else 0.0
        h5_group.attrs['end_time'] = self.end_time if self.end_time is not None else bag_info.duration_sec
        
        if skipped_before > 0 or skipped_after > 0:
            logger.info(f"Skipped {skipped_before} messages before window, {skipped_after} after window")
        logger.info(f"Extracted {message_count} GNSS messages to HDF5")
        
        return {
            'count': message_count,
            'duration_sec': float(h5_group.attrs['duration_sec']),
            'rate_hz': float(h5_group.attrs['rate_hz']),
        }


def extract_timeseries_data(
    bag_path: str,
    output_path: Path,
    imu_topic: str = "/imu/data",
    gnss_topic: str = "/gnss/fix",
    extract_imu: bool = True,
    extract_gnss: bool = True,
    start_time: Optional[float] = None,
    end_time: Optional[float] = None,
) -> Dict[str, Any]:
    """
    Extract all time-series data (IMU, GNSS) to HDF5 file.
    
    Args:
        bag_path: Path to ROSBag
        output_path: Path to output HDF5 file (e.g., data/rosbag_data.h5)
        imu_topic: IMU topic name
        gnss_topic: GNSS topic name
        extract_imu: Whether to extract IMU data
        extract_gnss: Whether to extract GNSS data
        start_time: Start time in seconds from bag start (None = from beginning)
        end_time: End time in seconds from bag start (None = until end)
        
    Returns:
        Dictionary with extraction statistics for all sensors
    """
    if not HAS_HDF5:
        raise ImportError("h5py is required for HDF5 extraction. Install with: pip install h5py")
    
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    
    logger.info(f"Extracting time-series data to: {output_path}")
    
    stats = {}
    
    with h5py.File(output_path, 'w') as f:
        # Add global metadata
        f.attrs['bag_path'] = str(bag_path)
        f.attrs['rosbag_name'] = Path(bag_path).name
        
        # Extract IMU
        if extract_imu:
            try:
                imu_group = f.create_group('imu')
                imu_extractor = IMUExtractor(bag_path, imu_topic, start_time, end_time)
                stats['imu'] = imu_extractor.extract_to_hdf5(imu_group)
            except Exception as e:
                logger.error(f"Failed to extract IMU data: {e}")
                stats['imu'] = {'error': str(e)}
        
        # Extract GNSS
        if extract_gnss:
            try:
                gnss_group = f.create_group('gnss')
                gnss_extractor = GNSSExtractor(bag_path, gnss_topic, start_time, end_time)
                stats['gnss'] = gnss_extractor.extract_to_hdf5(gnss_group)
            except Exception as e:
                logger.error(f"Failed to extract GNSS data: {e}")
                stats['gnss'] = {'error': str(e)}
        
        # Create placeholder groups for future data
        f.create_group('sync_indices')
        metadata_group = f.create_group('metadata')
        metadata_group.attrs['extraction_version'] = '1.0'
    
    logger.info(f"Time-series extraction complete: {output_path}")
    return stats
