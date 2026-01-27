"""
Pinhole camera model for 3D-to-2D projection.

This module implements the pinhole camera projection model to project
3D points in camera coordinates to 2D image coordinates.
"""

import logging
from typing import Tuple
import numpy as np

from nhai_lidar_iri.calibration.camera_intrinsics import CameraIntrinsics

logger = logging.getLogger(__name__)


class PinholeCamera:
    """
    Pinhole camera model for projecting 3D points to 2D image plane.
    
    Implements the standard pinhole camera projection:
        u = (fx * X / Z) + cx
        v = (fy * Y / Z) + cy
    
    where (X, Y, Z) are 3D coordinates in camera frame and (u, v) are
    pixel coordinates in the image.
    """
    
    def __init__(self, intrinsics: CameraIntrinsics):
        """
        Initialize pinhole camera model.
        
        Args:
            intrinsics: Camera intrinsic parameters
        """
        self.intrinsics = intrinsics
        self.K = intrinsics.K
        self.D = intrinsics.D
        self.width = intrinsics.width
        self.height = intrinsics.height
        
        # Cached intrinsic parameters for faster access
        self.fx = intrinsics.fx
        self.fy = intrinsics.fy
        self.cx = intrinsics.cx
        self.cy = intrinsics.cy
        
        logger.info(f"Initialized PinholeCamera: {self.width}x{self.height}, "
                   f"fx={self.fx:.2f}, fy={self.fy:.2f}")
    
    def project(
        self, 
        points_3d: np.ndarray,
        apply_distortion: bool = False,
        filter_behind_camera: bool = True,
        filter_out_of_bounds: bool = True
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Project 3D points in camera frame to 2D image coordinates.
        
        Args:
            points_3d: Nx3 array of 3D points in camera coordinate frame
                      Camera frame convention: X=right, Y=down, Z=forward
            apply_distortion: If True, apply lens distortion correction
                            (requires opencv-python)
            filter_behind_camera: If True, filter out points with Z <= 0
            filter_out_of_bounds: If True, filter out points outside image bounds
        
        Returns:
            Tuple containing:
                - pixel_coords: Nx2 array of pixel coordinates (u, v)
                - depths: N array of depths (Z values)
                - valid_mask: N boolean array indicating valid projections
        """
        points_3d = np.atleast_2d(points_3d)
        n_points = len(points_3d)
        
        if points_3d.shape[1] != 3:
            raise ValueError(
                f"points_3d must be Nx3, got shape {points_3d.shape}"
            )
        
        # Initialize validity mask (all valid initially)
        valid_mask = np.ones(n_points, dtype=bool)
        
        # Extract coordinates
        X = points_3d[:, 0]
        Y = points_3d[:, 1]
        Z = points_3d[:, 2]
        
        # Filter points behind camera (Z <= 0)
        if filter_behind_camera:
            behind_camera = Z <= 0
            valid_mask[behind_camera] = False
            
            n_behind = np.sum(behind_camera)
            if n_behind > 0:
                logger.debug(f"Filtered {n_behind}/{n_points} points behind camera")
        
        # Avoid division by zero
        Z_safe = np.where(Z > 0, Z, 1.0)
        
        # Pinhole projection
        if apply_distortion and np.any(self.D != 0):
            # Apply lens distortion using OpenCV
            pixel_coords = self._project_with_distortion(points_3d, valid_mask)
        else:
            # Simple pinhole projection (no distortion)
            u = (self.fx * X / Z_safe) + self.cx
            v = (self.fy * Y / Z_safe) + self.cy
            pixel_coords = np.column_stack([u, v])
        
        # Filter out-of-bounds points
        if filter_out_of_bounds:
            u = pixel_coords[:, 0]
            v = pixel_coords[:, 1]
            
            out_of_bounds = (
                (u < 0) | (u >= self.width) |
                (v < 0) | (v >= self.height)
            )
            
            valid_mask[out_of_bounds] = False
            
            n_oob = np.sum(out_of_bounds)
            if n_oob > 0:
                logger.debug(
                    f"Filtered {n_oob}/{n_points} points outside image bounds "
                    f"(0-{self.width}, 0-{self.height})"
                )
        
        depths = Z
        
        n_valid = np.sum(valid_mask)
        logger.debug(f"Projected {n_valid}/{n_points} points successfully")
        
        return pixel_coords, depths, valid_mask
    
    def _project_with_distortion(
        self, 
        points_3d: np.ndarray,
        valid_mask: np.ndarray
    ) -> np.ndarray:
        """
        Project 3D points with lens distortion correction.
        
        Uses OpenCV's projectPoints function to handle distortion.
        
        Args:
            points_3d: Nx3 array of 3D points in camera frame
            valid_mask: N boolean array indicating valid points
        
        Returns:
            Nx2 array of pixel coordinates with distortion applied
        """
        try:
            import cv2
        except ImportError:
            logger.warning(
                "OpenCV not available for distortion correction. "
                "Falling back to simple pinhole projection."
            )
            return self._project_simple(points_3d)
        
        # Only project valid points
        valid_points = points_3d[valid_mask]
        
        if len(valid_points) == 0:
            return np.zeros((len(points_3d), 2))
        
        # OpenCV's projectPoints expects points in camera frame
        # No rotation/translation (already in camera frame)
        rvec = np.zeros(3)
        tvec = np.zeros(3)
        
        # Project with distortion
        pixel_coords_valid, _ = cv2.projectPoints(
            valid_points.reshape(-1, 1, 3),
            rvec, tvec,
            self.K,
            self.D
        )
        
        pixel_coords_valid = pixel_coords_valid.reshape(-1, 2)
        
        # Fill in full array
        pixel_coords = np.zeros((len(points_3d), 2))
        pixel_coords[valid_mask] = pixel_coords_valid
        
        return pixel_coords
    
    def _project_simple(self, points_3d: np.ndarray) -> np.ndarray:
        """
        Simple pinhole projection without distortion.
        
        Args:
            points_3d: Nx3 array of 3D points
        
        Returns:
            Nx2 array of pixel coordinates
        """
        X = points_3d[:, 0]
        Y = points_3d[:, 1]
        Z = points_3d[:, 2]
        
        Z_safe = np.where(Z > 0, Z, 1.0)
        
        u = (self.fx * X / Z_safe) + self.cx
        v = (self.fy * Y / Z_safe) + self.cy
        
        return np.column_stack([u, v])
    
    def unproject(
        self,
        pixel_coords: np.ndarray,
        depths: np.ndarray
    ) -> np.ndarray:
        """
        Unproject 2D pixel coordinates with known depth to 3D points.
        
        Inverse of projection: given pixel coordinates and depth, compute
        the 3D point in camera frame.
        
        Args:
            pixel_coords: Nx2 array of pixel coordinates (u, v)
            depths: N array of depth values (Z)
        
        Returns:
            Nx3 array of 3D points in camera frame
        """
        pixel_coords = np.atleast_2d(pixel_coords)
        depths = np.atleast_1d(depths)
        
        if len(pixel_coords) != len(depths):
            raise ValueError(
                f"Number of pixel coordinates ({len(pixel_coords)}) must match "
                f"number of depths ({len(depths)})"
            )
        
        u = pixel_coords[:, 0]
        v = pixel_coords[:, 1]
        Z = depths
        
        # Inverse pinhole projection
        X = (u - self.cx) * Z / self.fx
        Y = (v - self.cy) * Z / self.fy
        
        points_3d = np.column_stack([X, Y, Z])
        return points_3d
    
    def __repr__(self) -> str:
        """String representation of camera model."""
        return (
            f"PinholeCamera(\n"
            f"  Resolution: {self.width}x{self.height}\n"
            f"  Intrinsics: fx={self.fx:.2f}, fy={self.fy:.2f}, "
            f"cx={self.cx:.2f}, cy={self.cy:.2f}\n"
            f")"
        )
