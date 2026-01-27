"""
Load extrinsic calibration from calibration files.

This module provides functionality to load and parse extrinsic transformation
matrices from the calibration files stored in the calibration/ directory.
"""

import logging
import re
from pathlib import Path
from typing import Tuple
import numpy as np

from nhai_lidar_iri.calibration.camera_intrinsics import ExtrinsicTransform

logger = logging.getLogger(__name__)


class ExtrinsicLoader:
    """
    Load extrinsic transformation matrices from calibration files.
    
    Reads calibration files containing transformation matrices and URDF joint
    definitions to extract lidar-to-camera transformations.
    """
    
    def __init__(self, calibration_dir: str = None):
        """
        Initialize extrinsic loader.
        
        Args:
            calibration_dir: Path to calibration directory. 
                           If None, uses default 'calibration/' in project root.
        """
        if calibration_dir is None:
            # Default to project calibration directory
            project_root = Path(__file__).parent.parent.parent.parent
            calibration_dir = project_root / "calibration"
        
        self.calibration_dir = Path(calibration_dir)
        
        if not self.calibration_dir.exists():
            raise FileNotFoundError(
                f"Calibration directory not found: {self.calibration_dir}"
            )
        
        logger.info(f"Initialized ExtrinsicLoader with directory: {self.calibration_dir}")
    
    def load_top_pair(self) -> ExtrinsicTransform:
        """
        Load extrinsic calibration for TOP sensor pair (Top Lidar ↔ Camera1).
        
        Reads from 'Top_Lidar_Camera_Extrinsics' file.
        
        Returns:
            ExtrinsicTransform: Transformation from lidar_128_top_lidar to camera frame
        """
        calib_file = self.calibration_dir / "Top_Lidar_Camera_Extrinsics"
        logger.info(f"Loading TOP pair extrinsics from: {calib_file}")
        
        return self._load_extrinsic_file(
            calib_file,
            source_frame="lidar_128_top_lidar",
            target_frame="camera1_optical_frame"
        )
    
    def load_front_pair(self) -> ExtrinsicTransform:
        """
        Load extrinsic calibration for FRONT sensor pair (Front Lidar ↔ Camera2).
        
        Reads from 'FB_Camera_Lidar_extrinsics' file.
        
        Returns:
            ExtrinsicTransform: Transformation from lidar_128 to camera frame
        """
        calib_file = self.calibration_dir / "FB_Camera_Lidar_extrinsics"
        logger.info(f"Loading FRONT pair extrinsics from: {calib_file}")
        
        return self._load_extrinsic_file(
            calib_file,
            source_frame="lidar_128",
            target_frame="camera2_optical_frame"
        )
    
    def _load_extrinsic_file(
        self, 
        file_path: Path, 
        source_frame: str,
        target_frame: str
    ) -> ExtrinsicTransform:
        """
        Load extrinsic transformation from calibration file.
        
        Args:
            file_path: Path to calibration file
            source_frame: Name of source coordinate frame (lidar)
            target_frame: Name of target coordinate frame (camera)
        
        Returns:
            ExtrinsicTransform: Parsed transformation
        
        Raises:
            FileNotFoundError: If calibration file doesn't exist
            ValueError: If file format is invalid or matrix cannot be parsed
        """
        if not file_path.exists():
            raise FileNotFoundError(f"Calibration file not found: {file_path}")
        
        with open(file_path, 'r') as f:
            content = f.read()
        
        # Try to extract 4x4 matrix from the file
        matrix = self._parse_matrix_from_text(content)
        
        if matrix is not None:
            # Validate matrix
            self._validate_transformation_matrix(matrix)
            
            transform = ExtrinsicTransform(
                transform=matrix,
                source_frame=source_frame,
                target_frame=target_frame
            )
            
            logger.info(f"✓ Successfully loaded extrinsics: {source_frame} → {target_frame}")
            logger.debug(f"Transformation matrix:\n{matrix}")
            
            return transform
        else:
            raise ValueError(f"Failed to parse transformation matrix from {file_path}")
    
    def _parse_matrix_from_text(self, text: str) -> np.ndarray:
        """
        Parse 4x4 transformation matrix from calibration file text.
        
        Looks for matrix in format:
        Matrix:
          row1_val1  row1_val2  row1_val3  row1_val4
          row2_val1  row2_val2  row2_val3  row2_val4
          row3_val1  row3_val2  row3_val3  row3_val4
          row4_val1  row4_val2  row4_val3  row4_val4
        
        Args:
            text: File content as string
        
        Returns:
            np.ndarray: 4x4 transformation matrix, or None if parsing fails
        """
        try:
            # Find "Matrix:" section
            matrix_match = re.search(r'Matrix:\s*\n(.*?)(?:\n\n|URDF|$)', text, re.DOTALL)
            
            if not matrix_match:
                logger.warning("Could not find 'Matrix:' section in calibration file")
                return None
            
            matrix_text = matrix_match.group(1).strip()
            
            # Parse matrix rows
            rows = []
            for line in matrix_text.split('\n'):
                line = line.strip()
                if not line:
                    continue
                
                # Extract numerical values (handles both spaces and tabs)
                values = [float(x) for x in line.split()]
                
                if len(values) == 4:
                    rows.append(values)
            
            if len(rows) != 4:
                logger.warning(f"Expected 4 rows in matrix, found {len(rows)}")
                return None
            
            matrix = np.array(rows)
            return matrix
            
        except Exception as e:
            logger.error(f"Error parsing matrix: {e}")
            return None
    
    def _validate_transformation_matrix(self, matrix: np.ndarray):
        """
        Validate that matrix is a valid SE(3) transformation.
        
        Checks:
        1. Shape is 4x4
        2. Bottom row is [0, 0, 0, 1]
        3. Rotation part is orthogonal (R @ R.T ≈ I)
        4. Determinant of rotation is +1 (proper rotation)
        
        Args:
            matrix: 4x4 transformation matrix to validate
        
        Raises:
            ValueError: If validation fails
        """
        # Check shape
        if matrix.shape != (4, 4):
            raise ValueError(f"Invalid matrix shape: {matrix.shape}, expected (4, 4)")
        
        # Check bottom row
        bottom_row = matrix[3, :]
        if not np.allclose(bottom_row, [0, 0, 0, 1], atol=1e-6):
            raise ValueError(
                f"Invalid homogeneous matrix: bottom row is {bottom_row}, "
                f"expected [0, 0, 0, 1]"
            )
        
        # Check rotation orthogonality
        R = matrix[:3, :3]
        should_be_identity = R @ R.T
        
        if not np.allclose(should_be_identity, np.eye(3), atol=1e-3):
            logger.warning(
                f"Rotation matrix may not be perfectly orthogonal. "
                f"R @ R.T =\n{should_be_identity}"
            )
        
        # Check determinant
        det = np.linalg.det(R)
        if not np.isclose(det, 1.0, atol=1e-2):
            logger.warning(
                f"Rotation determinant is {det:.6f}, expected 1.0. "
                f"This may indicate a reflection or scaling."
            )
    
    def load_all(self) -> dict:
        """
        Load extrinsics for all sensor pairs.
        
        Returns:
            dict: Dictionary with keys 'top' and 'front' containing ExtrinsicTransforms
        """
        extrinsics = {}
        
        try:
            extrinsics['top'] = self.load_top_pair()
        except Exception as e:
            logger.error(f"Failed to load TOP pair extrinsics: {e}")
            extrinsics['top'] = None
        
        try:
            extrinsics['front'] = self.load_front_pair()
        except Exception as e:
            logger.error(f"Failed to load FRONT pair extrinsics: {e}")
            extrinsics['front'] = None
        
        return extrinsics
