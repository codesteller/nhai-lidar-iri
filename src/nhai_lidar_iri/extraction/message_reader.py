"""
Message deserialization utilities for ROS2 messages.

This module provides utilities to deserialize and parse ROS2 messages
from rosbag files, including PointCloud2, Image, CompressedImage, etc.
"""

import logging
from typing import Optional, Tuple
import numpy as np

try:
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

logger = logging.getLogger(__name__)


def deserialize_ros_message(data: bytes, msg_type: str):
    """
    Deserialize a ROS2 message.
    
    Args:
        data: Serialized message bytes
        msg_type: Message type string (e.g., 'sensor_msgs/msg/PointCloud2')
        
    Returns:
        Deserialized message object
    """
    if not HAS_ROS2:
        raise ImportError("ROS2 is not available")
    
    msg_class = get_message(msg_type)
    return deserialize_message(data, msg_class)


def pointcloud2_to_array(pc_msg) -> np.ndarray:
    """
    Convert PointCloud2 message to numpy array.
    
    Args:
        pc_msg: sensor_msgs/msg/PointCloud2 message
        
    Returns:
        Tuple of (points, intensity) where points is numpy array of shape (N, 3)
    """
    # Map ROS field datatypes to numpy dtypes
    type_mappings = {
        1: np.int8, 2: np.uint8,
        3: np.int16, 4: np.uint16,
        5: np.int32, 6: np.uint32,
        7: np.float32, 8: np.float64
    }
    
    # Build structured dtype respecting field offsets
    dtype_list = []
    for field in pc_msg.fields:
        np_dtype = type_mappings.get(field.datatype, np.float32)
        dtype_list.append((field.name, np_dtype, field.offset))
    
    # Sort by offset to ensure correct ordering
    dtype_list.sort(key=lambda x: x[2])
    
    # Create dtype with proper byte alignment using point_step
    dtype = np.dtype({
        'names': [f[0] for f in dtype_list],
        'formats': [f[1] for f in dtype_list],
        'offsets': [f[2] for f in dtype_list],
        'itemsize': pc_msg.point_step
    })
    
    # Convert bytes to structured array
    try:
        cloud_array = np.frombuffer(pc_msg.data, dtype=dtype)
    except ValueError as e:
        # Fallback: try without itemsize constraint
        dtype_simple = [(f[0], f[1]) for f in dtype_list]
        cloud_array = np.frombuffer(pc_msg.data, dtype=dtype_simple)
    
    # Extract x, y, z coordinates
    points = np.zeros((len(cloud_array), 3), dtype=np.float32)
    points[:, 0] = cloud_array['x']
    points[:, 1] = cloud_array['y']
    points[:, 2] = cloud_array['z']
    
    # Get intensity if available
    intensity = None
    if 'intensity' in cloud_array.dtype.names:
        intensity = cloud_array['intensity'].astype(np.float32)
    elif 'i' in cloud_array.dtype.names:
        intensity = cloud_array['i'].astype(np.float32)
    
    return points, intensity


def compressed_image_to_array(img_msg) -> np.ndarray:
    """
    Convert CompressedImage message to numpy array.
    
    Args:
        img_msg: sensor_msgs/msg/CompressedImage message
        
    Returns:
        Numpy array representing the image (OpenCV format)
    """
    if not HAS_CV2:
        raise ImportError("OpenCV is not available")
    
    # Decode compressed image
    np_arr = np.frombuffer(img_msg.data, np.uint8)
    image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
    
    return image


def image_to_array(img_msg) -> np.ndarray:
    """
    Convert Image message to numpy array.
    
    Args:
        img_msg: sensor_msgs/msg/Image message
        
    Returns:
        Numpy array representing the image
    """
    # Determine dtype based on encoding
    if img_msg.encoding == "mono8" or img_msg.encoding == "8UC1":
        dtype = np.uint8
        channels = 1
    elif img_msg.encoding == "mono16" or img_msg.encoding == "16UC1":
        dtype = np.uint16
        channels = 1
    elif img_msg.encoding == "bgr8" or img_msg.encoding == "8UC3":
        dtype = np.uint8
        channels = 3
    elif img_msg.encoding == "rgb8":
        dtype = np.uint8
        channels = 3
    elif img_msg.encoding == "bgra8" or img_msg.encoding == "8UC4":
        dtype = np.uint8
        channels = 4
    elif img_msg.encoding == "32FC1":
        dtype = np.float32
        channels = 1
    else:
        logger.warning(f"Unknown image encoding: {img_msg.encoding}, assuming 8UC3")
        dtype = np.uint8
        channels = 3
    
    # Reshape data
    image = np.frombuffer(img_msg.data, dtype=dtype)
    
    if channels == 1:
        image = image.reshape((img_msg.height, img_msg.width))
    else:
        image = image.reshape((img_msg.height, img_msg.width, channels))
    
    # Convert RGB to BGR for OpenCV
    if img_msg.encoding == "rgb8" and HAS_CV2:
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    
    return image


def get_message_timestamp(msg) -> Tuple[int, float]:
    """
    Extract timestamp from a ROS message.
    
    Args:
        msg: ROS message with header
        
    Returns:
        Tuple of (timestamp_ns, timestamp_sec)
    """
    if hasattr(msg, 'header'):
        stamp = msg.header.stamp
        timestamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        timestamp_sec = stamp.sec + stamp.nanosec / 1e9
        return timestamp_ns, timestamp_sec
    
    return 0, 0.0
