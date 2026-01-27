"""
ROSBag2 reader utility for extracting sensor data.

This module provides utilities for reading ROS2 bag files and extracting
information about topics, message types, and timestamps.
"""

import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    HAS_ROSBAG2 = True
except ImportError:
    HAS_ROSBAG2 = False

logger = logging.getLogger(__name__)


@dataclass
class TopicInfo:
    """Information about a topic in the rosbag."""
    
    name: str
    msg_type: str
    msg_count: int
    serialization_format: str = "cdr"
    
    def __str__(self) -> str:
        return f"{self.name} [{self.msg_type}] ({self.msg_count} messages)"


@dataclass
class BagInfo:
    """Information about a ROS2 bag file."""
    
    path: Path
    duration_sec: float
    start_time_ns: int
    end_time_ns: int
    topics: List[TopicInfo]
    message_count: int
    storage_id: str = "mcap"
    
    @property
    def start_time_sec(self) -> float:
        """Convert start time from nanoseconds to seconds."""
        return self.start_time_ns / 1e9
    
    @property
    def end_time_sec(self) -> float:
        """Convert end time from nanoseconds to seconds."""
        return self.end_time_ns / 1e9
    
    def __str__(self) -> str:
        lines = [
            f"ROSBag: {self.path}",
            f"Duration: {self.duration_sec:.2f} seconds",
            f"Start: {self.start_time_sec:.3f} sec",
            f"End: {self.end_time_sec:.3f} sec",
            f"Messages: {self.message_count}",
            f"Storage: {self.storage_id}",
            f"Topics ({len(self.topics)}):",
        ]
        for topic in self.topics:
            lines.append(f"  - {topic}")
        return "\n".join(lines)


class ROSBagReader:
    """
    Reader for ROS2 bag files.
    
    This class provides utilities to read ROS2 bag files and extract
    topic information, message counts, and timestamps.
    """
    
    def __init__(self, bag_path: str):
        """
        Initialize the ROSBag reader.
        
        Args:
            bag_path: Path to the ROS2 bag file or directory
            
        Raises:
            ImportError: If rosbag2_py is not available
            FileNotFoundError: If bag path does not exist
        """
        if not HAS_ROSBAG2:
            raise ImportError(
                "rosbag2_py is not available. "
                "Please ensure ROS2 is installed and sourced."
            )
        
        self.bag_path = Path(bag_path)
        if not self.bag_path.exists():
            raise FileNotFoundError(f"ROSBag path does not exist: {bag_path}")
        
        self._reader: Optional[SequentialReader] = None
        self._bag_info: Optional[BagInfo] = None
        
        logger.info(f"Initialized ROSBagReader for: {self.bag_path}")
    
    def open(self) -> None:
        """Open the rosbag for reading."""
        if self._reader is not None:
            logger.warning("Reader already opened, closing previous reader")
            self.close()
        
        storage_options = StorageOptions(
            uri=str(self.bag_path),
            storage_id="mcap"  # Default to mcap, will auto-detect
        )
        converter_options = ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr"
        )
        
        self._reader = SequentialReader()
        self._reader.open(storage_options, converter_options)
        
        logger.info(f"Opened ROSBag: {self.bag_path}")
    
    def close(self) -> None:
        """Close the rosbag reader."""
        if self._reader is not None:
            del self._reader
            self._reader = None
            logger.info("Closed ROSBag reader")
    
    def __enter__(self):
        """Context manager entry."""
        self.open()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.close()
    
    def get_bag_info(self) -> BagInfo:
        """
        Get comprehensive information about the bag.
        
        Returns:
            BagInfo object containing bag metadata
        """
        if self._bag_info is not None:
            return self._bag_info
        
        if self._reader is None:
            self.open()
        
        # Get metadata
        metadata = self._reader.get_metadata()
        
        # Extract topic information
        topics = []
        for topic_metadata in metadata.topics_with_message_count:
            topics.append(TopicInfo(
                name=topic_metadata.topic_metadata.name,
                msg_type=topic_metadata.topic_metadata.type,
                msg_count=topic_metadata.message_count,
                serialization_format=topic_metadata.topic_metadata.serialization_format
            ))
        
        # Calculate duration and timestamps
        start_time_ns = metadata.starting_time.nanoseconds
        duration_ns = metadata.duration.nanoseconds
        end_time_ns = start_time_ns + duration_ns
        duration_sec = duration_ns / 1e9
        
        self._bag_info = BagInfo(
            path=self.bag_path,
            duration_sec=duration_sec,
            start_time_ns=start_time_ns,
            end_time_ns=end_time_ns,
            topics=topics,
            message_count=metadata.message_count,
            storage_id=metadata.storage_identifier
        )
        
        logger.info(f"Extracted bag info: {len(topics)} topics, "
                   f"{metadata.message_count} messages, "
                   f"{duration_sec:.2f} sec duration")
        
        return self._bag_info
    
    def get_topics(self) -> List[str]:
        """
        Get list of all topic names in the bag.
        
        Returns:
            List of topic names
        """
        bag_info = self.get_bag_info()
        return [topic.name for topic in bag_info.topics]
    
    def get_topic_info(self, topic_name: str) -> Optional[TopicInfo]:
        """
        Get information about a specific topic.
        
        Args:
            topic_name: Name of the topic
            
        Returns:
            TopicInfo if topic exists, None otherwise
        """
        bag_info = self.get_bag_info()
        for topic in bag_info.topics:
            if topic.name == topic_name:
                return topic
        return None
    
    def get_message_count(self, topic_name: Optional[str] = None) -> int:
        """
        Get message count for a topic or entire bag.
        
        Args:
            topic_name: Name of topic (None for total count)
            
        Returns:
            Message count
        """
        bag_info = self.get_bag_info()
        
        if topic_name is None:
            return bag_info.message_count
        
        topic_info = self.get_topic_info(topic_name)
        return topic_info.msg_count if topic_info else 0
    
    def get_topics_by_type(self, msg_type: str) -> List[str]:
        """
        Get all topics with a specific message type.
        
        Args:
            msg_type: Message type (e.g., 'sensor_msgs/msg/PointCloud2')
            
        Returns:
            List of topic names with the specified type
        """
        bag_info = self.get_bag_info()
        return [topic.name for topic in bag_info.topics 
                if topic.msg_type == msg_type]
    
    def get_sensor_topics(self) -> Dict[str, List[str]]:
        """
        Get sensor topics organized by type.
        
        Returns:
            Dictionary mapping sensor type to list of topics
        """
        bag_info = self.get_bag_info()
        sensors = {
            "lidar": [],
            "camera": [],
            "camera_info": [],
            "imu": [],
            "gnss": []
        }
        
        for topic in bag_info.topics:
            name = topic.name.lower()
            msg_type = topic.msg_type.lower()
            
            if "pointcloud2" in msg_type or "lidar" in name:
                sensors["lidar"].append(topic.name)
            elif "image" in msg_type and "camera_info" not in msg_type:
                sensors["camera"].append(topic.name)
            elif "camerainfo" in msg_type or "camera_info" in msg_type:
                sensors["camera_info"].append(topic.name)
            elif "imu" in msg_type or "imu" in name:
                sensors["imu"].append(topic.name)
            elif "navsat" in msg_type or "gnss" in name or "gps" in name:
                sensors["gnss"].append(topic.name)
        
        return sensors
    
    def print_summary(self) -> None:
        """Print a human-readable summary of the bag."""
        bag_info = self.get_bag_info()
        print(str(bag_info))
        
        # Print sensor breakdown
        sensors = self.get_sensor_topics()
        print("\nSensor Topics:")
        for sensor_type, topics in sensors.items():
            if topics:
                print(f"  {sensor_type.upper()}:")
                for topic in topics:
                    info = self.get_topic_info(topic)
                    print(f"    - {topic} ({info.msg_count} msgs)")


def get_rosbag_info(bag_path: str) -> BagInfo:
    """
    Convenience function to get bag info.
    
    Args:
        bag_path: Path to the ROS2 bag
        
    Returns:
        BagInfo object
    """
    with ROSBagReader(bag_path) as reader:
        return reader.get_bag_info()


def print_rosbag_summary(bag_path: str) -> None:
    """
    Convenience function to print bag summary.
    
    Args:
        bag_path: Path to the ROS2 bag
    """
    with ROSBagReader(bag_path) as reader:
        reader.print_summary()
