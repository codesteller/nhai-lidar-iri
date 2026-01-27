"""
Batch overlay generator for processing entire ROSbags or time ranges.

This module provides tools for generating LiDAR-camera overlays in batch mode
with organized output and progress tracking.
"""

import cv2
import numpy as np
from pathlib import Path
from typing import Optional, List, Tuple
from dataclasses import dataclass, field
from datetime import datetime
import json

from .lidar_projector import LidarProjector
from .depth_colorizer import DepthColorizer, ColorScheme
from .overlay_renderer import OverlayRenderer, OverlayConfig
from ..extraction.rosbag_reader import ROSBagReader
from ..extraction.message_reader import (
    deserialize_ros_message,
    compressed_image_to_array,
    pointcloud2_to_array
)


@dataclass
class BatchConfig:
    """Configuration for batch overlay generation."""
    
    output_dir: Path
    colorscheme: ColorScheme = ColorScheme.TURBO
    point_size: int = 3
    opacity: float = 0.8
    auto_depth_range: bool = True
    min_depth: float = 0.0
    max_depth: float = 100.0
    save_metadata: bool = True
    image_format: str = "jpg"
    image_quality: int = 95
    create_subdirs: bool = True
    
    def __post_init__(self):
        """Ensure output directory is a Path object."""
        if isinstance(self.output_dir, str):
            self.output_dir = Path(self.output_dir)


@dataclass
class GenerationMetadata:
    """Metadata for batch generation session."""
    
    timestamp: str = field(default_factory=lambda: datetime.now().isoformat())
    rosbag_path: str = ""
    lidar_topic: str = ""
    camera_topic: str = ""
    start_time: Optional[float] = None
    end_time: Optional[float] = None
    total_frames: int = 0
    successful_frames: int = 0
    failed_frames: int = 0
    colorscheme: str = ""
    point_size: int = 3
    opacity: float = 0.8
    output_directory: str = ""
    frame_metadata: List[dict] = field(default_factory=list)
    
    def to_dict(self) -> dict:
        """Convert to dictionary for JSON serialization."""
        return {
            'timestamp': self.timestamp,
            'rosbag_path': self.rosbag_path,
            'lidar_topic': self.lidar_topic,
            'camera_topic': self.camera_topic,
            'start_time': self.start_time,
            'end_time': self.end_time,
            'total_frames': self.total_frames,
            'successful_frames': self.successful_frames,
            'failed_frames': self.failed_frames,
            'colorscheme': self.colorscheme,
            'point_size': self.point_size,
            'opacity': self.opacity,
            'output_directory': self.output_directory,
            'frame_metadata': self.frame_metadata
        }


class BatchOverlayGenerator:
    """
    Generate LiDAR-camera overlays for entire datasets.
    
    Processes ROSbags or time ranges and saves overlay images to disk
    with organized directory structure and metadata.
    """
    
    def __init__(
        self,
        projector: LidarProjector,
        config: BatchConfig
    ):
        """
        Initialize batch generator.
        
        Args:
            projector: LidarProjector for point transformation
            config: Batch generation configuration
        """
        self.projector = projector
        self.config = config
        
        # Initialize colorizer and renderer
        self.colorizer = DepthColorizer(
            scheme=config.colorscheme,
            depth_min=config.min_depth,
            depth_max=config.max_depth,
            auto_range=config.auto_depth_range
        )
        
        overlay_config = OverlayConfig(
            point_size=config.point_size,
            alpha=config.opacity
        )
        self.renderer = OverlayRenderer(config=overlay_config)
        
        # Metadata tracking
        self.metadata = GenerationMetadata()
        
    def _setup_output_directory(self, sensor_pair: str = "default") -> Path:
        """
        Setup output directory structure.
        
        Args:
            sensor_pair: Name of sensor pair (e.g., "top", "front")
            
        Returns:
            Path to output directory for this sensor pair
        """
        if self.config.create_subdirs:
            output_path = self.config.output_dir / sensor_pair
        else:
            output_path = self.config.output_dir
            
        output_path.mkdir(parents=True, exist_ok=True)
        return output_path
        
    def _render_overlay(
        self,
        image: np.ndarray,
        point_cloud: np.ndarray
    ) -> Tuple[Optional[np.ndarray], dict]:
        """
        Render overlay for a single frame.
        
        Args:
            image: Camera image
            point_cloud: LiDAR point cloud (N, 3)
            
        Returns:
            Tuple of (overlay image, frame metadata dict)
        """
        frame_meta = {
            'input_points': len(point_cloud),
            'projected_points': 0,
            'success': False
        }
        
        try:
            # Project points
            projected = self.projector.project(point_cloud)
            
            if projected.pixels.size == 0:
                # No valid projections
                frame_meta['success'] = False
                return None, frame_meta
                
            frame_meta['projected_points'] = len(projected.pixels)
            
            # Render overlay (colorization happens inside renderer)
            overlay = self.renderer.render(
                image=image,
                projected_points=projected
            )
            
            frame_meta['success'] = True
            return overlay, frame_meta
            
        except Exception as e:
            frame_meta['error'] = str(e)
            return None, frame_meta
            
    def _save_image(
        self,
        image: np.ndarray,
        output_path: Path,
        frame_idx: int
    ) -> Optional[str]:
        """
        Save image to disk.
        
        Args:
            image: Image to save
            output_path: Output directory
            frame_idx: Frame index for filename
            
        Returns:
            Saved filename or None on error
        """
        filename = output_path / f"overlay_{frame_idx:06d}.{self.config.image_format}"
        
        try:
            if self.config.image_format.lower() in ['jpg', 'jpeg']:
                cv2.imwrite(
                    str(filename),
                    image,
                    [cv2.IMWRITE_JPEG_QUALITY, self.config.image_quality]
                )
            else:
                cv2.imwrite(str(filename), image)
                
            return str(filename)
        except Exception as e:
            print(f"Error saving {filename}: {e}")
            return None
            
    def _save_metadata(self, output_path: Path) -> None:
        """Save generation metadata to JSON file."""
        if not self.config.save_metadata:
            return
            
        metadata_file = output_path / "generation_metadata.json"
        self.metadata.output_directory = str(output_path)
        self.metadata.colorscheme = self.config.colorscheme.value
        self.metadata.point_size = self.config.point_size
        self.metadata.opacity = self.config.opacity
        
        try:
            with open(metadata_file, 'w') as f:
                json.dump(self.metadata.to_dict(), f, indent=2)
            print(f"Metadata saved to {metadata_file}")
        except Exception as e:
            print(f"Error saving metadata: {e}")
            
    def generate_from_arrays(
        self,
        images: List[np.ndarray],
        point_clouds: List[np.ndarray],
        sensor_pair: str = "default",
        verbose: bool = True
    ) -> dict:
        """
        Generate overlays from pre-loaded arrays.
        
        Args:
            images: List of camera images
            point_clouds: List of LiDAR point clouds
            sensor_pair: Name of sensor pair
            verbose: Print progress messages
            
        Returns:
            Dictionary with generation statistics
        """
        if len(images) != len(point_clouds):
            raise ValueError("Number of images must match number of point clouds")
            
        output_path = self._setup_output_directory(sensor_pair)
        
        total_frames = len(images)
        successful = 0
        failed = 0
        
        if verbose:
            print(f"\nGenerating {total_frames} overlay frames...")
            print(f"Output directory: {output_path}")
            
        for idx, (image, point_cloud) in enumerate(zip(images, point_clouds)):
            # Render overlay
            overlay, frame_meta = self._render_overlay(image, point_cloud)
            
            if overlay is not None and frame_meta['success']:
                # Save image
                filename = self._save_image(overlay, output_path, idx)
                if filename:
                    successful += 1
                    frame_meta['filename'] = filename
                    frame_meta['frame_index'] = idx
                    self.metadata.frame_metadata.append(frame_meta)
                else:
                    failed += 1
            else:
                failed += 1
                
            # Progress update
            if verbose and (idx + 1) % 10 == 0:
                print(f"Processed {idx + 1}/{total_frames} frames "
                      f"({successful} successful, {failed} failed)")
                      
        # Update metadata
        self.metadata.total_frames = total_frames
        self.metadata.successful_frames = successful
        self.metadata.failed_frames = failed
        
        # Save metadata
        self._save_metadata(output_path)
        
        if verbose:
            print(f"\nGeneration complete!")
            print(f"Successful: {successful}/{total_frames}")
            print(f"Failed: {failed}/{total_frames}")
            
        return {
            'total_frames': total_frames,
            'successful_frames': successful,
            'failed_frames': failed,
            'output_directory': str(output_path)
        }
        
    def generate_from_rosbag(
        self,
        rosbag_path: str,
        lidar_topic: str,
        camera_topic: str,
        sensor_pair: str = "default",
        start_time: Optional[float] = None,
        end_time: Optional[float] = None,
        max_frames: Optional[int] = None,
        verbose: bool = True
    ) -> dict:
        """
        Generate overlays directly from ROSbag.
        
        Args:
            rosbag_path: Path to ROSbag file
            lidar_topic: LiDAR topic name
            camera_topic: Camera topic name
            sensor_pair: Name of sensor pair (e.g., "top", "front")
            start_time: Start time in seconds (optional)
            end_time: End time in seconds (optional)
            max_frames: Maximum number of frames to process (optional)
            verbose: Print progress messages
            
        Returns:
            Dictionary with generation statistics
        """
        if verbose:
            print(f"Loading data from {rosbag_path}...")
            
        # Update metadata
        self.metadata.rosbag_path = rosbag_path
        self.metadata.lidar_topic = lidar_topic
        self.metadata.camera_topic = camera_topic
        self.metadata.start_time = start_time
        self.metadata.end_time = end_time
        
        images = []
        point_clouds = []
        timestamps = []
        
        with ROSBagReader(rosbag_path) as reader:
            # Get bag info for time filtering
            bag_info = reader.get_bag_info()
            bag_start_time = bag_info.start_time_sec
            
            # Get topic info
            camera_topic_info = reader.get_topic_info(camera_topic)
            lidar_topic_info = reader.get_topic_info(lidar_topic)
            
            if camera_topic_info is None:
                raise ValueError(f"Camera topic {camera_topic} not found in bag")
            if lidar_topic_info is None:
                raise ValueError(f"LiDAR topic {lidar_topic} not found in bag")
            
            # Calculate absolute time bounds
            time_min = bag_start_time + (start_time or 0)
            time_max = bag_start_time + (end_time if end_time is not None else float('inf'))
            
            # Read messages from bag
            if verbose:
                print(f"Reading messages from {camera_topic} and {lidar_topic}...")
            
            while reader._reader.has_next():
                topic, data, timestamp_ns = reader._reader.read_next()
                timestamp_sec = timestamp_ns / 1e9
                
                # Apply time filter
                if timestamp_sec < time_min:
                    continue
                if timestamp_sec > time_max:
                    break
                
                # Process camera images
                if topic == camera_topic:
                    if max_frames and len(images) >= max_frames:
                        continue
                    try:
                        msg = deserialize_ros_message(data, camera_topic_info.msg_type)
                        image = compressed_image_to_array(msg)
                        if image is not None:
                            images.append(image)
                            timestamps.append(timestamp_sec)
                    except Exception as e:
                        logger.warning(f"Failed to process camera image: {e}")
                        continue
                
                # Process LiDAR point clouds
                elif topic == lidar_topic:
                    if max_frames and len(point_clouds) >= max_frames:
                        continue
                    try:
                        msg = deserialize_ros_message(data, lidar_topic_info.msg_type)
                        points, _ = pointcloud2_to_array(msg)
                        if points is not None:
                            point_clouds.append(points)
                    except Exception as e:
                        logger.warning(f"Failed to process point cloud: {e}")
                        continue
                
                # Check if we have enough frames
                if max_frames and len(images) >= max_frames and len(point_clouds) >= max_frames:
                    break
                    
        # Trim to same length
        min_len = min(len(images), len(point_clouds))
        images = images[:min_len]
        point_clouds = point_clouds[:min_len]
        timestamps = timestamps[:min_len]
        
        if verbose:
            print(f"Loaded {min_len} synchronized frames")
            
        # Generate overlays
        return self.generate_from_arrays(
            images,
            point_clouds,
            sensor_pair=sensor_pair,
            verbose=verbose
        )
        
    def estimate_projection_stats(
        self,
        point_clouds: List[np.ndarray],
        verbose: bool = True
    ) -> dict:
        """
        Estimate projection statistics without rendering.
        
        Args:
            point_clouds: List of point clouds
            verbose: Print statistics
            
        Returns:
            Dictionary with projection statistics
        """
        total_points = 0
        projected_points = 0
        
        for pc in point_clouds:
            total_points += len(pc)
            projected = self.projector.project(pc)
            projected_points += len(projected.pixels)
            
        projection_rate = projected_points / total_points if total_points > 0 else 0
        
        stats = {
            'total_input_points': total_points,
            'total_projected_points': projected_points,
            'projection_rate': projection_rate,
            'frames_analyzed': len(point_clouds)
        }
        
        if verbose:
            print("\nProjection Statistics:")
            print(f"  Frames analyzed: {stats['frames_analyzed']}")
            print(f"  Total input points: {stats['total_input_points']:,}")
            print(f"  Projected points: {stats['total_projected_points']:,}")
            print(f"  Projection rate: {stats['projection_rate']:.1%}")
            
        return stats
