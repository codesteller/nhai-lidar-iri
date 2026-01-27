"""
LiDAR-to-Camera Projector for NHAI LiDAR IRI Project.

This module provides functionality to project 3D LiDAR points onto 2D camera images
using calibration data (intrinsics and extrinsics).
"""

import numpy as np
from typing import Tuple, Optional
from dataclasses import dataclass

from .camera_intrinsics import CameraIntrinsics, ExtrinsicTransform
from .camera_model import PinholeCamera


@dataclass
class ProjectedPoints:
    """
    Result of projecting LiDAR points onto camera image.
    
    Attributes:
        pixels: (N, 2) array of pixel coordinates [u, v]
        depths: (N,) array of depth values (distance from camera)
        valid_mask: (N,) boolean array indicating which points are valid
        point_indices: (N,) array of original point indices that were valid
    """
    pixels: np.ndarray
    depths: np.ndarray
    valid_mask: np.ndarray
    point_indices: np.ndarray
    
    @property
    def valid_pixels(self) -> np.ndarray:
        """Return only valid pixel coordinates."""
        return self.pixels[self.valid_mask]
    
    @property
    def valid_depths(self) -> np.ndarray:
        """Return only valid depth values."""
        return self.depths[self.valid_mask]
    
    @property
    def num_valid(self) -> int:
        """Return number of valid projected points."""
        return np.sum(self.valid_mask)
    
    @property
    def num_total(self) -> int:
        """Return total number of points attempted."""
        return len(self.valid_mask)


class LidarProjector:
    """
    Projects 3D LiDAR points onto 2D camera images.
    
    This class handles the complete pipeline:
    1. Transform LiDAR points to camera coordinate frame
    2. Project 3D points to 2D pixel coordinates
    3. Filter invalid projections (behind camera, out of bounds)
    
    Attributes:
        intrinsics: Camera intrinsic parameters
        extrinsics: LiDAR-to-camera transformation
        camera_model: Pinhole camera projection model
    """
    
    def __init__(
        self,
        intrinsics: CameraIntrinsics,
        extrinsics: ExtrinsicTransform
    ):
        """
        Initialize LiDAR projector.
        
        Args:
            intrinsics: Camera intrinsic parameters
            extrinsics: Transformation from LiDAR frame to camera frame
        """
        self.intrinsics = intrinsics
        self.extrinsics = extrinsics
        self.camera_model = PinholeCamera(intrinsics)
    
    def project(
        self,
        lidar_points: np.ndarray,
        return_indices: bool = True
    ) -> ProjectedPoints:
        """
        Project LiDAR points onto camera image.
        
        Args:
            lidar_points: (N, 3) or (N, 4) array of 3D points in LiDAR frame
                         If (N, 4), assumes homogeneous coordinates or includes intensity
            return_indices: Whether to return original point indices
        
        Returns:
            ProjectedPoints object containing pixels, depths, and validity masks
        
        Example:
            >>> projector = LidarProjector(intrinsics, extrinsics)
            >>> lidar_points = np.array([[10.0, 0.0, 0.0], [5.0, 1.0, 0.5]])
            >>> result = projector.project(lidar_points)
            >>> print(f"Valid points: {result.num_valid}/{result.num_total}")
            >>> print(f"Pixels: {result.valid_pixels}")
        """
        # Ensure we have (N, 3) points
        if lidar_points.shape[1] == 4:
            # If homogeneous or with intensity, take only XYZ
            lidar_points = lidar_points[:, :3]
        elif lidar_points.shape[1] != 3:
            raise ValueError(f"Expected (N, 3) or (N, 4) points, got shape {lidar_points.shape}")
        
        # Transform points from LiDAR frame to camera frame
        camera_points = self._transform_to_camera_frame(lidar_points)
        
        # Project to image plane
        pixels, depths, valid_mask = self.camera_model.project(camera_points)
        
        # Get original indices of valid points
        if return_indices:
            point_indices = np.where(valid_mask)[0]
        else:
            point_indices = np.array([], dtype=np.int32)
        
        return ProjectedPoints(
            pixels=pixels,
            depths=depths,
            valid_mask=valid_mask,
            point_indices=point_indices
        )
    
    def project_with_intensities(
        self,
        lidar_points: np.ndarray,
        intensities: Optional[np.ndarray] = None
    ) -> Tuple[ProjectedPoints, np.ndarray]:
        """
        Project LiDAR points and preserve intensity values.
        
        Args:
            lidar_points: (N, 3) or (N, 4) array of 3D points
                         If (N, 4), the 4th column is treated as intensity
            intensities: Optional (N,) array of intensity values
                        If None and lidar_points is (N, 4), uses 4th column
        
        Returns:
            Tuple of:
                - ProjectedPoints object
                - (M,) array of intensities for valid projected points only
        
        Raises:
            ValueError: If intensities cannot be determined from inputs
        """
        # Extract intensities if not provided
        if intensities is None:
            if lidar_points.shape[1] == 4:
                intensities = lidar_points[:, 3]
                points_xyz = lidar_points[:, :3]
            else:
                raise ValueError(
                    "Intensities must be provided or lidar_points must be (N, 4)"
                )
        else:
            points_xyz = lidar_points[:, :3] if lidar_points.shape[1] >= 3 else lidar_points
            if len(intensities) != len(points_xyz):
                raise ValueError(
                    f"Intensity array length {len(intensities)} must match "
                    f"point count {len(points_xyz)}"
                )
        
        # Project points
        result = self.project(points_xyz)
        
        # Filter intensities to valid points only
        valid_intensities = intensities[result.valid_mask]
        
        return result, valid_intensities
    
    def _transform_to_camera_frame(self, lidar_points: np.ndarray) -> np.ndarray:
        """
        Transform points from LiDAR frame to camera frame.
        
        Args:
            lidar_points: (N, 3) array of points in LiDAR coordinate system
        
        Returns:
            (N, 3) array of points in camera coordinate system
        """
        # Convert to homogeneous coordinates
        N = len(lidar_points)
        points_homogeneous = np.hstack([
            lidar_points,
            np.ones((N, 1))
        ])
        
        # Apply transformation: P_camera = T_lidar_to_camera @ P_lidar
        camera_points_homogeneous = (self.extrinsics.transform @ points_homogeneous.T).T
        
        # Convert back to 3D (drop homogeneous coordinate)
        camera_points = camera_points_homogeneous[:, :3]
        
        return camera_points
    
    def estimate_projection_stats(
        self, 
        lidar_points: np.ndarray,
        sample_size: Optional[int] = None
    ) -> dict:
        """
        Estimate projection statistics without full projection.
        
        Useful for understanding what fraction of LiDAR points will be visible.
        
        Args:
            lidar_points: (N, 3) array of LiDAR points
            sample_size: If provided, randomly sample this many points for estimation
        
        Returns:
            Dictionary with keys:
                - 'total_points': Number of input points
                - 'valid_projections': Number of valid projected points
                - 'visible_fraction': Fraction of points visible in camera
                - 'behind_camera': Number of points behind camera
                - 'out_of_bounds': Number of points outside image bounds
        """
        # Sample if requested
        if sample_size is not None and sample_size < len(lidar_points):
            indices = np.random.choice(len(lidar_points), sample_size, replace=False)
            points_to_test = lidar_points[indices]
        else:
            points_to_test = lidar_points
        
        # Project
        result = self.project(points_to_test, return_indices=False)
        
        # Transform to camera frame to check what's behind
        camera_points = self._transform_to_camera_frame(points_to_test)
        behind_camera = np.sum(camera_points[:, 2] <= 0)
        
        # Calculate statistics
        total = len(points_to_test)
        valid = result.num_valid
        invalid = total - valid
        
        return {
            'total_points': total,
            'valid_projections': valid,
            'visible_fraction': valid / total if total > 0 else 0.0,
            'behind_camera': behind_camera,
            'out_of_bounds': invalid - behind_camera
        }
