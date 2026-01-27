"""
Sensor calibration utilities for NHAI Lidar IRI.

This module provides tools for handling calibration data including:
- Camera intrinsic parameters extraction from ROS bags
- Extrinsic transformation loading from calibration files  
- Pinhole camera projection model for 3D-to-2D projection
- LiDAR-to-camera projection pipeline
- Depth colorization for visualization
- Overlay rendering for LiDAR-camera fusion
- Batch overlay generation
"""

from nhai_lidar_iri.calibration.camera_intrinsics import (
    CameraIntrinsics,
    ExtrinsicTransform
)
from nhai_lidar_iri.calibration.intrinsic_extractor import IntrinsicExtractor
from nhai_lidar_iri.calibration.extrinsic_loader import ExtrinsicLoader
from nhai_lidar_iri.calibration.camera_model import PinholeCamera
from nhai_lidar_iri.calibration.lidar_projector import (
    LidarProjector,
    ProjectedPoints
)
from nhai_lidar_iri.calibration.depth_colorizer import (
    DepthColorizer,
    ColorScheme
)
from nhai_lidar_iri.calibration.overlay_renderer import (
    OverlayRenderer,
    OverlayConfig
)
from nhai_lidar_iri.calibration.batch_generator import (
    BatchOverlayGenerator,
    BatchConfig,
    GenerationMetadata
)

__all__ = [
    # Phase A: Calibration Foundation
    'CameraIntrinsics',
    'ExtrinsicTransform',
    'IntrinsicExtractor',
    'ExtrinsicLoader',
    'PinholeCamera',
    # Phase B: Projection Pipeline
    'LidarProjector',
    'ProjectedPoints',
    'DepthColorizer',
    'ColorScheme',
    'OverlayRenderer',
    'OverlayConfig',
    # Phase C: Batch Generation
    'BatchOverlayGenerator',
    'BatchConfig',
    'GenerationMetadata',
]

