"""
Camera intrinsic parameters and related data structures.

This module defines dataclasses for storing camera intrinsic parameters
extracted from ROS camera_info messages.
"""

from dataclasses import dataclass
from typing import Tuple
import numpy as np


@dataclass
class CameraIntrinsics:
    """
    Camera intrinsic parameters following ROS sensor_msgs/CameraInfo convention.
    
    Attributes:
        K: 3x3 camera intrinsic matrix (row-major order)
           [[fx,  0, cx],
            [ 0, fy, cy],
            [ 0,  0,  1]]
        D: Distortion coefficients (k1, k2, t1, t2, k3)
        width: Image width in pixels
        height: Image height in pixels
        distortion_model: Distortion model name (e.g., 'plumb_bob', 'rational_polynomial')
        R: 3x3 rectification matrix (identity for monocular cameras)
        P: 3x4 projection matrix [K | 0] for monocular cameras
    """
    K: np.ndarray  # 3x3 intrinsic matrix
    D: np.ndarray  # Distortion coefficients
    width: int
    height: int
    distortion_model: str = "plumb_bob"
    R: np.ndarray = None  # 3x3 rectification matrix
    P: np.ndarray = None  # 3x4 projection matrix
    
    def __post_init__(self):
        """Validate and convert arrays to numpy arrays."""
        self.K = np.array(self.K).reshape(3, 3)
        self.D = np.array(self.D).flatten()
        
        if self.R is not None:
            self.R = np.array(self.R).reshape(3, 3)
        else:
            self.R = np.eye(3)
            
        if self.P is not None:
            self.P = np.array(self.P).reshape(3, 4)
        else:
            # Default: P = [K | 0]
            self.P = np.hstack([self.K, np.zeros((3, 1))])
    
    @property
    def fx(self) -> float:
        """Focal length in x direction (pixels)."""
        return self.K[0, 0]
    
    @property
    def fy(self) -> float:
        """Focal length in y direction (pixels)."""
        return self.K[1, 1]
    
    @property
    def cx(self) -> float:
        """Principal point x coordinate (pixels)."""
        return self.K[0, 2]
    
    @property
    def cy(self) -> float:
        """Principal point y coordinate (pixels)."""
        return self.K[1, 2]
    
    @property
    def focal_length_mm(self) -> Tuple[float, float]:
        """
        Estimate focal length in millimeters (requires sensor size).
        Returns (fx_mm, fy_mm). Note: This is an approximation.
        """
        # Typical sensor size assumptions (can be overridden)
        # Assuming 1/2.3" sensor (common in many cameras)
        sensor_width_mm = 6.17  # mm
        sensor_height_mm = 4.55  # mm
        
        fx_mm = self.fx * sensor_width_mm / self.width
        fy_mm = self.fy * sensor_height_mm / self.height
        return fx_mm, fy_mm
    
    def __repr__(self) -> str:
        """String representation of camera intrinsics."""
        return (
            f"CameraIntrinsics(\n"
            f"  Resolution: {self.width}x{self.height}\n"
            f"  fx={self.fx:.2f}, fy={self.fy:.2f}\n"
            f"  cx={self.cx:.2f}, cy={self.cy:.2f}\n"
            f"  Distortion model: {self.distortion_model}\n"
            f"  Distortion coeffs: {self.D}\n"
            f")"
        )


@dataclass
class ExtrinsicTransform:
    """
    Extrinsic transformation between two coordinate frames.
    
    Represents the transformation from source frame to target frame as a
    4x4 homogeneous transformation matrix.
    
    Attributes:
        transform: 4x4 transformation matrix (source → target)
        source_frame: Name of the source coordinate frame
        target_frame: Name of the target coordinate frame
    """
    transform: np.ndarray  # 4x4 transformation matrix
    source_frame: str
    target_frame: str
    
    def __post_init__(self):
        """Validate transformation matrix."""
        self.transform = np.array(self.transform).reshape(4, 4)
        
        # Validate it's a valid homogeneous transformation
        if not np.allclose(self.transform[3, :], [0, 0, 0, 1]):
            raise ValueError(
                f"Invalid transformation matrix: bottom row must be [0, 0, 0, 1], "
                f"got {self.transform[3, :]}"
            )
    
    @property
    def rotation(self) -> np.ndarray:
        """Get 3x3 rotation matrix."""
        return self.transform[:3, :3]
    
    @property
    def translation(self) -> np.ndarray:
        """Get 3x1 translation vector."""
        return self.transform[:3, 3]
    
    def inverse(self) -> 'ExtrinsicTransform':
        """
        Compute inverse transformation (target → source).
        
        Returns:
            ExtrinsicTransform: Inverse transformation
        """
        R = self.rotation
        t = self.translation
        
        # Inverse transformation
        R_inv = R.T
        t_inv = -R_inv @ t
        
        T_inv = np.eye(4)
        T_inv[:3, :3] = R_inv
        T_inv[:3, 3] = t_inv
        
        return ExtrinsicTransform(
            transform=T_inv,
            source_frame=self.target_frame,
            target_frame=self.source_frame
        )
    
    def __repr__(self) -> str:
        """String representation of extrinsic transform."""
        return (
            f"ExtrinsicTransform({self.source_frame} → {self.target_frame})\n"
            f"Rotation:\n{self.rotation}\n"
            f"Translation: {self.translation}\n"
        )
