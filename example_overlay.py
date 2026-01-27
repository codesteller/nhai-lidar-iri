#!/usr/bin/env python3
"""
Example script demonstrating LiDAR-camera overlay usage.

This script shows different ways to use the overlay visualization tools:
1. Interactive viewer with custom settings
2. Batch overlay generation
3. Calibration validation

Run from project root:
    python example_overlay.py
"""

from pathlib import Path
import numpy as np

from src.nhai_lidar_iri.calibration import (
    CameraIntrinsics,
    ExtrinsicTransform,
    IntrinsicExtractor,
    PinholeCamera,
    LidarProjector,
    DepthColorizer,
    ColorScheme,
    OverlayRenderer,
    OverlayConfig,
    BatchOverlayGenerator,
    BatchConfig,
)
from src.nhai_lidar_iri.calibration.extrinsic_loader import load_top_pair
from src.nhai_lidar_iri.visualization import OverlayViewer, ViewerConfig


def example_1_interactive_viewer():
    """
    Example 1: Interactive overlay viewer with custom settings.
    
    This demonstrates viewing LiDAR-camera overlays interactively with
    real-time parameter adjustments.
    """
    print("\n" + "="*60)
    print("Example 1: Interactive Overlay Viewer")
    print("="*60)
    
    # Configuration
    rosbag_path = "NHAI_rosbags/example_bag.db3"  # Update with your bag path
    calibration_dir = Path("calibration")
    
    # Check if files exist
    if not Path(rosbag_path).exists():
        print(f"⚠ ROSbag not found: {rosbag_path}")
        print("Please update the rosbag_path in this script")
        return
        
    if not calibration_dir.exists():
        print(f"⚠ Calibration directory not found: {calibration_dir}")
        return
    
    print(f"ROSbag: {rosbag_path}")
    print(f"Calibration: {calibration_dir}")
    
    # Load calibration
    print("\nLoading calibration...")
    
    # Extract camera intrinsics from rosbag
    camera_info_topic = "/camera1/camera_info"
    with IntrinsicExtractor(rosbag_path) as extractor:
        intrinsics = extractor.extract(camera_info_topic)
        
    if intrinsics is None:
        print(f"Failed to extract intrinsics from {camera_info_topic}")
        return
        
    print(f"  Resolution: {intrinsics.width}x{intrinsics.height}")
    print(f"  Focal length: fx={intrinsics.fx:.1f}, fy={intrinsics.fy:.1f}")
    
    # Load extrinsics
    lidar_extrinsics, camera_extrinsics = load_top_pair(calibration_dir)
    print(f"  Extrinsics: {lidar_extrinsics.source_frame} -> {lidar_extrinsics.target_frame}")
    
    # Create projection pipeline
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(lidar_extrinsics, camera)
    
    # Configure viewer with custom settings
    viewer_config = ViewerConfig(
        initial_colorscheme=ColorScheme.TURBO,  # Try: JET, VIRIDIS, PLASMA
        initial_point_size=3,
        initial_opacity=0.8,
        auto_depth_range=True  # Automatically adjust depth range
    )
    
    viewer = OverlayViewer(projector, viewer_config)
    
    # View from rosbag
    print("\nStarting interactive viewer...")
    print("Controls:")
    print("  SPACE - Play/Pause")
    print("  n/N   - Next/Previous frame")
    print("  o/O   - Toggle overlay")
    print("  c/C   - Cycle color scheme")
    print("  +/-   - Adjust point size")
    print("  [/]   - Adjust opacity")
    print("  s/S   - Save frame")
    print("  q/Q   - Quit")
    
    viewer.view_from_rosbag(
        rosbag_path=rosbag_path,
        lidar_topic="/lidar_128_top/points",
        camera_topic="/camera1/image_raw/compressed",
        start_time=0.0,
        end_time=10.0,  # First 10 seconds
        max_frames=100,  # Limit to 100 frames
        auto_play=False  # Start paused
    )
    
    print("Viewer closed")


def example_2_batch_generation():
    """
    Example 2: Batch overlay generation.
    
    This demonstrates generating overlays for an entire dataset and
    saving them to disk for later review.
    """
    print("\n" + "="*60)
    print("Example 2: Batch Overlay Generation")
    print("="*60)
    
    # Configuration
    rosbag_path = "NHAI_rosbags/example_bag.db3"
    calibration_dir = Path("calibration")
    output_dir = Path("overlay_output")
    
    # Check files
    if not Path(rosbag_path).exists():
        print(f"⚠ ROSbag not found: {rosbag_path}")
        return
        
    if not calibration_dir.exists():
        print(f"⚠ Calibration directory not found: {calibration_dir}")
        return
    
    print(f"ROSbag: {rosbag_path}")
    print(f"Output: {output_dir}")
    
    # Load calibration
    print("\nLoading calibration...")
    
    camera_info_topic = "/camera1/camera_info"
    with IntrinsicExtractor(rosbag_path) as extractor:
        intrinsics = extractor.extract(camera_info_topic)
        
    if intrinsics is None:
        print(f"Failed to extract intrinsics")
        return
        
    lidar_extrinsics, _ = load_top_pair(calibration_dir)
    
    # Create pipeline
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(lidar_extrinsics, camera)
    
    # Configure batch generation
    batch_config = BatchConfig(
        output_dir=output_dir,
        colorscheme=ColorScheme.JET,  # Different color scheme
        point_size=4,  # Larger points
        opacity=0.7,
        image_format="jpg",
        image_quality=95,
        save_metadata=True  # Save metadata JSON
    )
    
    generator = BatchOverlayGenerator(projector, batch_config)
    
    # Generate overlays
    print("\nGenerating overlays...")
    
    stats = generator.generate_from_rosbag(
        rosbag_path=rosbag_path,
        lidar_topic="/lidar_128_top/points",
        camera_topic="/camera1/image_raw/compressed",
        sensor_pair="top",
        start_time=0.0,
        end_time=5.0,  # First 5 seconds
        max_frames=50,  # Limit frames
        verbose=True
    )
    
    print(f"\n✓ Generation complete!")
    print(f"  Output: {stats['output_directory']}")
    print(f"  Successful: {stats['successful_frames']}/{stats['total_frames']}")


def example_3_manual_pipeline():
    """
    Example 3: Manual pipeline usage.
    
    This demonstrates using the projection components manually for
    custom processing workflows.
    """
    print("\n" + "="*60)
    print("Example 3: Manual Pipeline Usage")
    print("="*60)
    
    # Create synthetic data for demonstration
    print("\nUsing synthetic data for demonstration...")
    
    # Synthetic camera intrinsics (1920x1080 camera)
    intrinsics = CameraIntrinsics(
        K=np.array([
            [1000.0, 0.0, 960.0],
            [0.0, 1000.0, 540.0],
            [0.0, 0.0, 1.0]
        ]),
        distortion=np.zeros(5),
        width=1920,
        height=1080
    )
    
    # Synthetic extrinsics (lidar 0.5m above and 0.2m ahead of camera)
    extrinsics = ExtrinsicTransform(
        transform=np.array([
            [1.0, 0.0, 0.0, 0.2],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.5],
            [0.0, 0.0, 0.0, 1.0]
        ]),
        source_frame="lidar",
        target_frame="camera"
    )
    
    # Create pipeline
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(extrinsics, camera)
    
    # Generate synthetic point cloud (ground plane + some objects)
    print("Creating synthetic point cloud...")
    points = []
    
    # Ground plane (100 points)
    for i in range(10):
        for j in range(10):
            x = 5.0 + i * 1.0  # 5-15m ahead
            y = -2.5 + j * 0.5  # -2.5 to 2.5m lateral
            z = -0.5  # 0.5m below lidar
            points.append([x, y, z])
    
    # Add some "objects" (taller points)
    for i in range(5):
        x = 10.0 + i * 2.0
        y = -1.0
        z = 0.5  # Above ground
        points.append([x, y, z])
    
    point_cloud = np.array(points)
    print(f"  Created {len(point_cloud)} points")
    
    # Project to image
    print("\nProjecting to image...")
    projected = projector.project_with_intensity(point_cloud)
    print(f"  Projected {len(projected.pixel_coords)} points")
    print(f"  Depth range: {projected.depths.min():.1f}m - {projected.depths.max():.1f}m")
    
    # Colorize by depth
    print("\nColorizing...")
    colorizer = DepthColorizer(
        colorscheme=ColorScheme.VIRIDIS,
        auto_range=True
    )
    colors = colorizer.colorize(projected.depths)
    print(f"  Applied {colorizer.colorscheme.value} colormap")
    
    # Create synthetic image
    image = np.ones((1080, 1920, 3), dtype=np.uint8) * 128  # Gray background
    
    # Render overlay
    print("\nRendering overlay...")
    renderer = OverlayRenderer(
        config=OverlayConfig(point_size=5, opacity=0.9)
    )
    overlay = renderer.render(
        image=image,
        pixel_coords=projected.pixel_coords,
        colors=colors
    )
    
    # Get statistics
    stats = renderer.get_statistics()
    print(f"  Rendered {stats['points_rendered']} points")
    print(f"  Clipped {stats['points_clipped']} points")
    
    # Save result
    import cv2
    output_file = "example_overlay_manual.jpg"
    cv2.imwrite(output_file, overlay)
    print(f"\n✓ Saved overlay to {output_file}")


def main():
    """Run all examples."""
    print("="*60)
    print("LiDAR-Camera Overlay Examples")
    print("="*60)
    
    # Example 3 always works (synthetic data)
    example_3_manual_pipeline()
    
    # Examples 1 and 2 require actual data
    print("\n" + "="*60)
    print("Note: Examples 1 and 2 require actual ROSbag data")
    print("Update the rosbag_path in this script to run them")
    print("="*60)
    
    # Uncomment to run with real data:
    # example_1_interactive_viewer()
    # example_2_batch_generation()


if __name__ == "__main__":
    main()
