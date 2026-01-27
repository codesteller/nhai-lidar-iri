"""
Extract camera intrinsic parameters from ROS bag files.

This module provides functionality to extract camera calibration information
from sensor_msgs/CameraInfo messages stored in ROS bag files.
"""

import logging
from pathlib import Path
from typing import Optional, Dict

from nhai_lidar_iri.extraction import ROSBagReader
from nhai_lidar_iri.extraction.message_reader import deserialize_ros_message
from nhai_lidar_iri.calibration.camera_intrinsics import CameraIntrinsics

logger = logging.getLogger(__name__)


class IntrinsicExtractor:
    """
    Extract camera intrinsic parameters from ROSBag camera_info topics.
    
    This class reads sensor_msgs/CameraInfo messages from a ROS bag file
    and extracts the camera calibration parameters including intrinsic matrix,
    distortion coefficients, and image dimensions.
    """
    
    def __init__(self, bag_path: str):
        """
        Initialize intrinsic extractor.
        
        Args:
            bag_path: Path to ROSBag file
        """
        self.bag_path = Path(bag_path)
        if not self.bag_path.exists():
            raise FileNotFoundError(f"ROSBag not found: {bag_path}")
        
        self.reader = ROSBagReader(str(self.bag_path))
        logger.info(f"Initialized IntrinsicExtractor for {self.bag_path}")
    
    def extract(self, camera_info_topic: str) -> CameraIntrinsics:
        """
        Extract camera intrinsics from specified camera_info topic.
        
        Args:
            camera_info_topic: Topic name for camera_info (e.g., '/camera1/camera_info')
        
        Returns:
            CameraIntrinsics: Extracted camera intrinsic parameters
        
        Raises:
            ValueError: If topic not found or no messages available
            RuntimeError: If message deserialization fails
        """
        logger.info(f"Extracting camera intrinsics from topic: {camera_info_topic}")
        
        # Check if topic exists
        bag_info = self.reader.get_bag_info()
        available_topics = {topic.name: topic.msg_type for topic in bag_info.topics}
        
        if camera_info_topic not in available_topics:
            raise ValueError(
                f"Topic {camera_info_topic} not found in bag. "
                f"Available camera_info topics: "
                f"{[t for t in available_topics if 'camera_info' in t.lower()]}"
            )
        
        # Verify it's a CameraInfo topic
        msg_type = available_topics[camera_info_topic]
        if "CameraInfo" not in msg_type:
            raise ValueError(
                f"Topic {camera_info_topic} has type {msg_type}, expected CameraInfo"
            )
        
        # Read the first CameraInfo message (intrinsics are static)
        camera_info_msg = None
        msg_count = 0
        
        # Open the reader
        self.reader.open()
        
        # Iterate through messages using the internal reader
        while self.reader._reader.has_next():
            topic, data, timestamp = self.reader._reader.read_next()
            
            if topic != camera_info_topic:
                continue
            
            try:
                camera_info_msg = deserialize_ros_message(data, msg_type)
                msg_count += 1
                break  # Only need one message
            except Exception as e:
                logger.warning(f"Failed to deserialize message: {e}")
                continue
        
        self.reader.close()
        
        if camera_info_msg is None:
            raise RuntimeError(
                f"Failed to extract CameraInfo from {camera_info_topic}. "
                f"No valid messages found (checked {msg_count} messages)."
            )
        
        logger.info(f"Successfully extracted CameraInfo from {camera_info_topic}")
        
        # Parse CameraInfo message
        return self._parse_camera_info(camera_info_msg)
    
    def _parse_camera_info(self, camera_info) -> CameraIntrinsics:
        """
        Parse ROS CameraInfo message to CameraIntrinsics dataclass.
        
        Args:
            camera_info: Deserialized sensor_msgs/CameraInfo message
        
        Returns:
            CameraIntrinsics: Parsed camera parameters
        """
        # Extract intrinsic matrix K (3x3, row-major)
        K = list(camera_info.k) if hasattr(camera_info, 'k') else camera_info.K
        
        # Extract distortion coefficients
        D = list(camera_info.d) if hasattr(camera_info, 'd') else camera_info.D
        
        # Extract image dimensions
        width = camera_info.width
        height = camera_info.height
        
        # Extract distortion model
        distortion_model = camera_info.distortion_model
        
        # Extract rectification matrix (optional)
        R = list(camera_info.r) if hasattr(camera_info, 'r') else camera_info.R
        
        # Extract projection matrix (optional)
        P = list(camera_info.p) if hasattr(camera_info, 'p') else camera_info.P
        
        intrinsics = CameraIntrinsics(
            K=K,
            D=D,
            width=width,
            height=height,
            distortion_model=distortion_model,
            R=R,
            P=P
        )
        
        logger.debug(f"Parsed CameraIntrinsics:\n{intrinsics}")
        return intrinsics
    
    def extract_all_cameras(self) -> Dict[str, CameraIntrinsics]:
        """
        Extract intrinsics from all camera_info topics in the bag.
        
        Returns:
            Dict[str, CameraIntrinsics]: Dictionary mapping topic names to intrinsics
        """
        bag_info = self.reader.get_bag_info()
        camera_info_topics = [
            topic.name for topic in bag_info.topics 
            if 'camera_info' in topic.name.lower() and 'CameraInfo' in topic.msg_type
        ]
        
        logger.info(f"Found {len(camera_info_topics)} camera_info topics")
        
        all_intrinsics = {}
        for topic in camera_info_topics:
            try:
                intrinsics = self.extract(topic)
                all_intrinsics[topic] = intrinsics
                logger.info(f"✓ Extracted intrinsics from {topic}")
            except Exception as e:
                logger.error(f"✗ Failed to extract from {topic}: {e}")
        
        return all_intrinsics
    
    def __enter__(self):
        """Context manager entry."""
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        pass  # Reader cleanup happens automatically
