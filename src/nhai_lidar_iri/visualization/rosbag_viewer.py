"""
Live ROSBag viewer for camera and lidar data.

This module provides tools to visualize sensor data directly from rosbag files
without extracting data to disk first.
"""

import logging
from pathlib import Path
from typing import Optional, Dict, List
import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

try:
    import open3d as o3d
    HAS_O3D = True
except ImportError:
    HAS_O3D = False

from nhai_lidar_iri.extraction import ROSBagReader
from nhai_lidar_iri.extraction.message_reader import (
    deserialize_ros_message,
    pointcloud2_to_array,
    compressed_image_to_array,
    image_to_array,
    get_message_timestamp,
)

logger = logging.getLogger(__name__)


class ROSBagViewer:
    """
    Interactive viewer for ROSBag sensor data.
    
    Supports visualization of:
    - Camera images (compressed and raw)
    - Lidar point clouds
    - Multiple synchronized sensors
    """
    
    def __init__(self, bag_path: str):
        """
        Initialize the viewer.
        
        Args:
            bag_path: Path to the ROSBag
        """
        self.bag_path = Path(bag_path)
        self.reader = ROSBagReader(str(self.bag_path))
        
        # Visualization state
        self.current_frame = 0
        self.paused = False
        self.running = True
        
        logger.info(f"Initialized ROSBagViewer for: {self.bag_path}")
    
    def view_camera(
        self,
        topic: str,
        window_name: Optional[str] = None,
        skip_frames: int = 1,
        save_dir: Optional[Path] = None,
        max_frames: Optional[int] = None,
        start_time: Optional[float] = None,
        end_time: Optional[float] = None
    ) -> None:
        """
        View camera images from a topic.
        
        Args:
            topic: Camera topic name
            window_name: Window name (default: topic name)
            skip_frames: Skip every N frames for faster playback
            save_dir: If provided, save frames to this directory instead of displaying
            max_frames: Maximum number of frames to process
            start_time: Start time in seconds from bag start (None = from beginning)
            end_time: End time in seconds from bag start (None = until end)
        """
        if not HAS_CV2:
            raise ImportError("OpenCV is required for camera visualization")
        
        window_name = window_name or topic.replace("/", "_")
        use_display = save_dir is None
        
        # Create save directory if needed
        if save_dir:
            save_dir = Path(save_dir)
            save_dir.mkdir(parents=True, exist_ok=True)
            logger.info(f"Saving frames to: {save_dir}")
        
        with self.reader as reader:
            reader.open()
            
            # Get topic info
            topic_info = reader.get_topic_info(topic)
            if topic_info is None:
                logger.error(f"Topic not found: {topic}")
                return
            
            logger.info(f"Viewing camera: {topic}")
            logger.info(f"Message type: {topic_info.msg_type}")
            logger.info(f"Total messages: {topic_info.msg_count}")
            
            # Get bag start time for relative time filtering
            bag_info = reader.get_bag_info()
            bag_start_time = bag_info.start_time_sec
            
            # Calculate absolute time bounds
            time_min = bag_start_time + (start_time or 0)
            time_max = bag_start_time + (end_time if end_time is not None else float('inf'))
            
            if start_time is not None or end_time is not None:
                logger.info(f"Time window: {start_time or 0:.2f}s to {end_time or 'end'}s")
            
            if use_display:
                logger.info("Controls: [SPACE] pause/resume, [Q] quit, [N] next frame (when paused)")
                try:
                    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(window_name, 1280, 720)
                except cv2.error as e:
                    logger.error(f"Cannot create window (OpenCV GUI not available): {e}")
                    logger.info("Try using --save option to save frames to disk instead")
                    return
            
            frame_idx = 0
            saved_count = 0
            is_compressed = "CompressedImage" in topic_info.msg_type
            
            # Iterate through messages
            while reader._reader.has_next():
                topic_name, data, timestamp_ns = reader._reader.read_next()
                
                if topic_name != topic:
                    continue
                
                # Convert bag timestamp to seconds
                bag_timestamp_sec = timestamp_ns / 1e9
                
                # Apply time window filter FIRST (before deserialization)
                if bag_timestamp_sec < time_min:
                    continue
                if bag_timestamp_sec > time_max:
                    logger.info(f"Reached end time: {end_time}s")
                    break
                
                frame_idx += 1
                
                # Skip frames if skip_frames > 0
                if skip_frames > 0 and frame_idx % (skip_frames + 1) != 0:
                    continue
                
                # Check max frames limit
                if max_frames and saved_count >= max_frames:
                    logger.info(f"Reached maximum frame limit: {max_frames}")
                    break
                
                # Deserialize message
                try:
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    
                    # Convert to image
                    if is_compressed:
                        image = compressed_image_to_array(msg)
                    else:
                        image = image_to_array(msg)
                    
                    if image is None:
                        continue
                    
                    # Add info overlay
                    info_text = f"Frame: {frame_idx}/{topic_info.msg_count} | Time: {bag_timestamp_sec:.3f}s"
                    cv2.putText(
                        image, info_text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
                    )
                    
                    if save_dir:
                        # Save to disk
                        frame_filename = f"frame_{saved_count:06d}_{bag_timestamp_sec:.3f}.jpg"
                        frame_path = save_dir / frame_filename
                        cv2.imwrite(str(frame_path), image)
                        saved_count += 1
                        
                        if saved_count % 10 == 0:
                            logger.info(f"Saved {saved_count} frames...")
                    else:
                        # Display interactively
                        cv2.imshow(window_name, image)
                        
                        # Handle key presses
                        key = cv2.waitKey(1 if not self.paused else 0) & 0xFF
                        
                        if key == ord('q'):
                            logger.info("Quit requested")
                            break
                        elif key == ord(' '):
                            self.paused = not self.paused
                            logger.info(f"{'Paused' if self.paused else 'Resumed'}")
                        elif key == ord('n') and self.paused:
                            # Next frame when paused
                            continue
                
                except Exception as e:
                    logger.error(f"Error processing frame {frame_idx}: {e}")
                    continue
            
            if use_display:
                cv2.destroyAllWindows()
            
            if save_dir:
                logger.info(f"Saved {saved_count} frames to {save_dir}")
            else:
                logger.info(f"Finished viewing {frame_idx} frames")
    
    def view_pointcloud(
        self,
        topic: str,
        skip_frames: int = 1,
        point_size: float = 1.0,
        save_dir: Optional[Path] = None,
        max_frames: Optional[int] = None,
        start_time: Optional[float] = None,
        end_time: Optional[float] = None
    ) -> None:
        """
        View point cloud from a topic using Open3D.
        
        Args:
            topic: Point cloud topic name
            skip_frames: Skip every N frames
            point_size: Point size for rendering
            save_dir: Directory to save PLY files (if None, display interactively)
            max_frames: Maximum number of frames to save (None = all)
            start_time: Start time in seconds from bag start (None = from beginning)
            end_time: End time in seconds from bag start (None = until end)
        """
        if not HAS_O3D:
            raise ImportError("Open3D is required for point cloud visualization")
        
        with self.reader as reader:
            reader.open()
            
            # Get topic info
            topic_info = reader.get_topic_info(topic)
            if topic_info is None:
                logger.error(f"Topic not found: {topic}")
                return
            
            logger.info(f"Viewing point cloud: {topic}")
            logger.info(f"Message type: {topic_info.msg_type}")
            logger.info(f"Total messages: {topic_info.msg_count}")
            
            # Get bag start time for relative time filtering
            bag_info = reader.get_bag_info()
            bag_start_time = bag_info.start_time_sec
            
            # Calculate absolute time bounds
            time_min = bag_start_time + (start_time or 0)
            time_max = bag_start_time + (end_time if end_time is not None else float('inf'))
            
            if start_time is not None or end_time is not None:
                logger.info(f"Time window: {start_time or 0:.2f}s to {end_time or 'end'}s")
            
            # Setup save or display mode
            if save_dir:
                save_dir.mkdir(parents=True, exist_ok=True)
                logger.info(f"Saving point clouds to: {save_dir}")
                if max_frames:
                    logger.info(f"Will save up to {max_frames} frames")
                use_display = False
            else:
                logger.info("Controls: [Q] quit, [SPACE] next frame")
                use_display = True
                # Create visualizer
                vis = o3d.visualization.Visualizer()
                vis.create_window(window_name=topic.replace("/", "_"))
                
                # Setup render options
                opt = vis.get_render_option()
                opt.point_size = point_size
                opt.background_color = np.array([0.1, 0.1, 0.1])
            
            pcd = o3d.geometry.PointCloud()
            if use_display:
                vis.add_geometry(pcd)
            
            frame_idx = 0
            saved_count = 0
            first_frame = True
            
            # Iterate through messages
            while reader._reader.has_next():
                # Check if reached max frames
                if max_frames and saved_count >= max_frames:
                    logger.info(f"Reached maximum frames limit: {max_frames}")
                    break
                
                topic_name, data, timestamp_ns = reader._reader.read_next()
                
                if topic_name != topic:
                    continue
                
                # Convert bag timestamp to seconds
                bag_timestamp_sec = timestamp_ns / 1e9
                
                # Apply time window filter FIRST (before deserialization)
                if bag_timestamp_sec < time_min:
                    continue
                if bag_timestamp_sec > time_max:
                    logger.info(f"Reached end time: {end_time}s")
                    break
                
                frame_idx += 1
                
                # Skip frames if skip_frames > 0
                if skip_frames > 0 and frame_idx % (skip_frames + 1) != 0:
                    continue
                
                # Deserialize message
                try:
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    points, intensity = pointcloud2_to_array(msg)
                    
                    # Update point cloud
                    pcd.points = o3d.utility.Vector3dVector(points)
                    
                    # Color by intensity if available
                    if intensity is not None:
                        # Normalize intensity to 0-1
                        colors = np.zeros((len(points), 3))
                        intensity_norm = (intensity - intensity.min()) / (intensity.max() - intensity.min() + 1e-6)
                        colors[:, 0] = intensity_norm  # Red channel
                        colors[:, 1] = intensity_norm  # Green channel
                        colors[:, 2] = intensity_norm  # Blue channel
                        pcd.colors = o3d.utility.Vector3dVector(colors)
                    else:
                        # Default white color
                        pcd.paint_uniform_color([0.7, 0.7, 0.7])
                    
                    if save_dir:
                        # Save to disk as PLY file
                        frame_filename = f"pointcloud_{saved_count:06d}_{bag_timestamp_sec:.3f}.ply"
                        frame_path = save_dir / frame_filename
                        o3d.io.write_point_cloud(str(frame_path), pcd)
                        saved_count += 1
                        
                        if saved_count % 10 == 0:
                            logger.info(f"Saved {saved_count} point clouds...")
                    else:
                        # Display interactively
                        vis.update_geometry(pcd)
                        
                        if first_frame:
                            vis.reset_view_point(True)
                            first_frame = False
                        
                        vis.poll_events()
                        vis.update_renderer()
                        
                        logger.info(f"Frame {frame_idx}/{topic_info.msg_count} | "
                                  f"Points: {len(points)} | Time: {timestamp_sec:.3f}s")
                        
                        # Check for quit
                        if not vis.poll_events():
                            break
                
                except Exception as e:
                    logger.error(f"Error processing frame {frame_idx}: {e}")
                    continue
            
            if use_display:
                vis.destroy_window()
            
            if save_dir:
                logger.info(f"Saved {saved_count} point clouds to {save_dir}")
            else:
                logger.info(f"Finished viewing {frame_idx} frames")
    
    def view_multi_camera(
        self,
        topics: List[str],
        skip_frames: int = 1
    ) -> None:
        """
        View multiple camera streams simultaneously.
        
        Args:
            topics: List of camera topic names
            skip_frames: Skip every N frames
        """
        if not HAS_CV2:
            raise ImportError("OpenCV is required for camera visualization")
        
        with self.reader as reader:
            reader.open()
            
            # Verify topics exist
            valid_topics = []
            for topic in topics:
                info = reader.get_topic_info(topic)
                if info:
                    valid_topics.append((topic, info))
                else:
                    logger.warning(f"Topic not found: {topic}")
            
            if not valid_topics:
                logger.error("No valid topics found")
                return
            
            logger.info(f"Viewing {len(valid_topics)} camera streams")
            logger.info("Controls: [SPACE] pause/resume, [Q] quit")
            
            # Create windows
            windows = {}
            for topic, info in valid_topics:
                window_name = topic.replace("/", "_")
                cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(window_name, 640, 480)
                windows[topic] = (window_name, info)
            
            frame_idx = 0
            
            # Iterate through messages
            while reader._reader.has_next():
                topic_name, data, timestamp = reader._reader.read_next()
                
                if topic_name not in windows:
                    continue
                
                frame_idx += 1
                
                # Skip frames if skip_frames > 0
                if skip_frames > 0 and frame_idx % (skip_frames + 1) != 0:
                    continue
                
                window_name, topic_info = windows[topic_name]
                is_compressed = "CompressedImage" in topic_info.msg_type
                
                try:
                    msg = deserialize_ros_message(data, topic_info.msg_type)
                    
                    if is_compressed:
                        image = compressed_image_to_array(msg)
                    else:
                        image = image_to_array(msg)
                    
                    if image is None:
                        continue
                    
                    _, timestamp_sec = get_message_timestamp(msg)
                    
                    # Add overlay
                    info_text = f"{topic_name} | {timestamp_sec:.3f}s"
                    cv2.putText(
                        image, info_text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
                    )
                    
                    cv2.imshow(window_name, image)
                    
                    # Handle key presses
                    key = cv2.waitKey(1 if not self.paused else 0) & 0xFF
                    
                    if key == ord('q'):
                        logger.info("Quit requested")
                        break
                    elif key == ord(' '):
                        self.paused = not self.paused
                        logger.info(f"{'Paused' if self.paused else 'Resumed'}")
                
                except Exception as e:
                    logger.error(f"Error processing frame: {e}")
                    continue
            
            cv2.destroyAllWindows()
            logger.info("Finished viewing")
