"""
Interactive overlay viewer for LiDAR-camera projections.

This module provides an interactive visualization tool for viewing LiDAR points
projected onto camera images with real-time adjustments.
"""

import cv2
import numpy as np
from pathlib import Path
from typing import Optional, Dict, Tuple
from dataclasses import dataclass

from ..calibration.lidar_projector import LidarProjector
from ..calibration.depth_colorizer import DepthColorizer, ColorScheme
from ..calibration.overlay_renderer import OverlayRenderer, OverlayConfig
from ..extraction.rosbag_reader import ROSBagReader
from ..extraction.message_reader import (
    deserialize_ros_message,
    compressed_image_to_array,
    pointcloud2_to_array
)


@dataclass
class ViewerConfig:
    """Configuration for overlay viewer."""
    
    window_name: str = "LiDAR-Camera Overlay"
    initial_colorscheme: ColorScheme = ColorScheme.TURBO
    initial_point_size: int = 3
    initial_opacity: float = 0.8
    enable_overlay: bool = True
    auto_depth_range: bool = True
    min_depth: float = 0.0
    max_depth: float = 100.0


class OverlayViewer:
    """
    Interactive viewer for LiDAR-camera overlay visualization.
    
    Supports frame navigation, color scheme switching, and parameter adjustments.
    """
    
    def __init__(
        self,
        projector: LidarProjector,
        config: Optional[ViewerConfig] = None
    ):
        """
        Initialize the overlay viewer.
        
        Args:
            projector: LidarProjector for transforming and projecting points
            config: Optional viewer configuration
        """
        self.projector = projector
        self.config = config or ViewerConfig()
        
        # Initialize colorizer and renderer with current settings
        self.colorizer = DepthColorizer(
            scheme=self.config.initial_colorscheme,
            depth_min=self.config.min_depth,
            depth_max=self.config.max_depth,
            auto_range=self.config.auto_depth_range
        )
        
        overlay_config = OverlayConfig(
            point_size=self.config.initial_point_size,
            alpha=self.config.initial_opacity
        )
        self.renderer = OverlayRenderer(config=overlay_config)
        
        # Viewer state
        self.current_frame = 0
        self.overlay_enabled = self.config.enable_overlay
        self.paused = False
        
        # Cache for frames
        self._frame_cache: Dict[int, Tuple[np.ndarray, np.ndarray]] = {}
        
    def set_colorscheme(self, scheme: ColorScheme) -> None:
        """Change the color scheme."""
        self.colorizer = DepthColorizer(
            scheme=scheme,
            depth_min=self.config.min_depth,
            depth_max=self.config.max_depth,
            auto_range=self.config.auto_depth_range
        )
        
    def set_point_size(self, size: int) -> None:
        """Change point size."""
        self.renderer.config.point_size = max(1, min(10, size))
        
    def set_opacity(self, opacity: float) -> None:
        """Change overlay opacity."""
        self.renderer.config.alpha = max(0.0, min(1.0, opacity))
        
    def toggle_overlay(self) -> None:
        """Toggle overlay visibility."""
        self.overlay_enabled = not self.overlay_enabled
        
    def _render_frame(
        self,
        image: np.ndarray,
        point_cloud: np.ndarray
    ) -> np.ndarray:
        """
        Render a single frame with overlay.
        
        Args:
            image: Camera image (H, W, 3)
            point_cloud: LiDAR point cloud (N, 3)
            
        Returns:
            Rendered image with overlay
        """
        if not self.overlay_enabled:
            return image.copy()
            
        # Project points to image
        projected = self.projector.project(point_cloud)
        
        # Debug info for first frame
        if not hasattr(self, '_debug_shown'):
            print(f"\nProjection Debug Info:")
            print(f"  Input points: {len(point_cloud)}")
            print(f"  Projected points: {len(projected.pixels) if projected.pixels.size > 0 else 0}")
            print(f"  Depths range: {projected.depths.min():.2f} - {projected.depths.max():.2f}m" if projected.depths.size > 0 else "  No depths")
            if projected.pixels.size > 0:
                print(f"  Pixel coords range: x=[{projected.pixels[:, 0].min():.0f}, {projected.pixels[:, 0].max():.0f}], y=[{projected.pixels[:, 1].min():.0f}, {projected.pixels[:, 1].max():.0f}]")
                print(f"  Image size: {image.shape[1]}x{image.shape[0]}")
            self._debug_shown = True
        
        if projected.pixels.size == 0:
            return image.copy()
        
        # Render overlay (colorization happens inside renderer)
        overlay = self.renderer.render(
            image=image,
            projected_points=projected
        )
        
        return overlay
        
    def _add_info_overlay(
        self,
        image: np.ndarray,
        frame_idx: int,
        total_frames: int,
        point_count: int
    ) -> np.ndarray:
        """Add informational text overlay to image."""
        img = image.copy()
        
        # Prepare text
        info_lines = [
            f"Frame: {frame_idx + 1}/{total_frames}",
            f"LiDAR Points: {point_count}",
            f"Overlay: {'ON' if self.overlay_enabled else 'OFF'}",
            f"Color: {self.colorizer.scheme.value}",
            f"Size: {self.renderer.config.point_size}px",
            f"Opacity: {self.renderer.config.alpha:.2f}",
            "",
            "Controls:",
            "  SPACE - Play/Pause",
            "  n/N - Next frame",
            "  p/P - Previous frame",
            "  o/O - Toggle overlay",
            "  c/C - Cycle color scheme",
            "  +/- - Point size",
            "  [/] - Opacity",
            "  s/S - Save frame",
            "  q/Q/ESC - Quit"
        ]
        
        # Draw semi-transparent background
        h, w = img.shape[:2]
        overlay_height = len(info_lines) * 25 + 20
        overlay_width = 250
        
        overlay_bg = img.copy()
        cv2.rectangle(
            overlay_bg,
            (10, 10),
            (overlay_width, overlay_height),
            (0, 0, 0),
            -1
        )
        cv2.addWeighted(overlay_bg, 0.5, img, 0.5, 0, img)
        
        # Draw text
        y_offset = 30
        for line in info_lines:
            cv2.putText(
                img,
                line,
                (20, y_offset),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
                cv2.LINE_AA
            )
            y_offset += 25
            
        return img
        
    def view_sequence(
        self,
        images: list[np.ndarray],
        point_clouds: list[np.ndarray],
        auto_play: bool = False
    ) -> None:
        """
        View a sequence of image-pointcloud pairs interactively.
        
        Args:
            images: List of camera images
            point_clouds: List of LiDAR point clouds
            auto_play: Start in auto-play mode
        """
        if len(images) != len(point_clouds):
            raise ValueError("Number of images must match number of point clouds")
            
        if len(images) == 0:
            print("No frames to display")
            return
            
        total_frames = len(images)
        self.current_frame = 0
        self.paused = not auto_play
        
        # Create window
        cv2.namedWindow(self.config.window_name, cv2.WINDOW_NORMAL)
        
        # Color schemes for cycling
        schemes = list(ColorScheme)
        
        # Find initial scheme index
        try:
            scheme_idx = schemes.index(self.config.initial_colorscheme)
        except ValueError:
            # Fallback to first scheme if initial not found
            print(f"Warning: Color scheme {self.config.initial_colorscheme} not found, using {schemes[0]}")
            scheme_idx = 0
        
        print(f"\nViewing {total_frames} frames...")
        print("Press 'h' for help")
        
        while True:
            # Render current frame
            image = images[self.current_frame]
            point_cloud = point_clouds[self.current_frame]
            
            rendered = self._render_frame(image, point_cloud)
            
            # Add info overlay
            point_count = len(point_cloud) if self.overlay_enabled else 0
            display = self._add_info_overlay(
                rendered,
                self.current_frame,
                total_frames,
                point_count
            )
            
            # Show frame
            cv2.imshow(self.config.window_name, display)
            
            # Handle keyboard input
            wait_time = 30 if not self.paused else 0
            key = cv2.waitKey(wait_time) & 0xFF
            
            if key == ord('q') or key == ord('Q') or key == 27:  # ESC
                break
            elif key == ord(' '):  # SPACE
                self.paused = not self.paused
            elif key == ord('n') or key == ord('N'):
                self.current_frame = (self.current_frame + 1) % total_frames
            elif key == ord('p') or key == ord('P'):
                self.current_frame = (self.current_frame - 1) % total_frames
            elif key == ord('o') or key == ord('O'):
                self.toggle_overlay()
            elif key == ord('c') or key == ord('C'):
                scheme_idx = (scheme_idx + 1) % len(schemes)
                self.set_colorscheme(schemes[scheme_idx])
            elif key == ord('+') or key == ord('='):
                self.set_point_size(self.renderer.config.point_size + 1)
            elif key == ord('-') or key == ord('_'):
                self.set_point_size(self.renderer.config.point_size - 1)
            elif key == ord('['):
                self.set_opacity(self.renderer.config.opacity - 0.1)
            elif key == ord(']'):
                self.set_opacity(self.renderer.config.opacity + 0.1)
            elif key == ord('s') or key == ord('S'):
                self._save_frame(display, self.current_frame)
            elif key == ord('h') or key == ord('H'):
                self._print_help()
                
            # Auto-advance if not paused
            if not self.paused:
                self.current_frame = (self.current_frame + 1) % total_frames
                
        cv2.destroyAllWindows()
        print("Viewer closed")
        
    def _save_frame(self, image: np.ndarray, frame_idx: int) -> None:
        """Save current frame to disk."""
        output_dir = Path("overlay_frames")
        output_dir.mkdir(exist_ok=True)
        
        filename = output_dir / f"frame_{frame_idx:06d}.jpg"
        cv2.imwrite(str(filename), image)
        print(f"Saved frame to {filename}")
        
    def _print_help(self) -> None:
        """Print help message."""
        help_text = """
        ====================================
        LiDAR-Camera Overlay Viewer Controls
        ====================================
        
        Navigation:
          SPACE     - Play/Pause
          n/N       - Next frame
          p/P       - Previous frame
          
        Visualization:
          o/O       - Toggle overlay on/off
          c/C       - Cycle color scheme
          +/-       - Increase/Decrease point size
          [/]       - Decrease/Increase opacity
          
        Other:
          s/S       - Save current frame
          h/H       - Show this help
          q/Q/ESC   - Quit viewer
          
        ====================================
        """
        print(help_text)
        
    def view_from_rosbag(
        self,
        rosbag_path: str,
        lidar_topic: str,
        camera_topic: str,
        start_time: Optional[float] = None,
        end_time: Optional[float] = None,
        max_frames: Optional[int] = None,
        auto_play: bool = False
    ) -> None:
        """
        View overlay directly from ROSbag.
        
        Args:
            rosbag_path: Path to ROSbag file
            lidar_topic: LiDAR topic name
            camera_topic: Camera topic name
            start_time: Start time in seconds (optional)
            end_time: End time in seconds (optional)
            max_frames: Maximum number of frames to load (optional)
            auto_play: Start in auto-play mode
        """
        print(f"Loading data from {rosbag_path}...")
        
        images = []
        point_clouds = []
        timestamps_cam = []
        timestamps_lidar = []
        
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
            print(f"Reading messages from {camera_topic} and {lidar_topic}...")
            
            msg_count = 0
            while reader._reader.has_next():
                topic, data, timestamp_ns = reader._reader.read_next()
                timestamp_sec = timestamp_ns / 1e9
                msg_count += 1
                
                # Progress indicator every 100 messages
                if msg_count % 100 == 0:
                    print(f"  Processed {msg_count} messages... (images: {len(images)}, clouds: {len(point_clouds)})", end='\r')
                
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
                            timestamps_cam.append(timestamp_sec)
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
                            timestamps_lidar.append(timestamp_sec)
                    except Exception as e:
                        logger.warning(f"Failed to process point cloud: {e}")
                        continue
                
                # Check if we have enough frames
                if max_frames and len(images) >= max_frames and len(point_clouds) >= max_frames:
                    break
            
            print(f"\n  Total messages processed: {msg_count}")
                    
        # Trim to same length
        min_len = min(len(images), len(point_clouds))
        images = images[:min_len]
        point_clouds = point_clouds[:min_len]
        
        print(f"Loaded {min_len} synchronized frames")
        
        # View sequence
        self.view_sequence(images, point_clouds, auto_play=auto_play)
