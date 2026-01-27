#!/usr/bin/env python3
"""
Overlay LiDAR points onto camera images from ROSbag.

This script reads LiDAR and camera data from a ROSbag, applies calibration,
and displays/saves the overlay visualization.

Usage:
    python overlay_lidar_on_image.py <rosbag_path> --sensor {top,front} [options]

Examples:
    # Interactive viewer for top sensor pair
    python overlay_lidar_on_image.py NHAI_rosbags/my_bag.db3 --sensor top
    
    # Generate and save overlays for first 10 seconds
    python overlay_lidar_on_image.py NHAI_rosbags/my_bag.db3 --sensor front --save --end-time 10
    
    # Use custom color scheme and point size
    python overlay_lidar_on_image.py NHAI_rosbags/my_bag.db3 --sensor top --colorscheme jet --point-size 5
"""

import argparse
import sys
from pathlib import Path

from src.nhai_lidar_iri.calibration import (
    IntrinsicExtractor,
    ExtrinsicLoader,
    PinholeCamera,
    LidarProjector,
    BatchOverlayGenerator,
    BatchConfig,
    ColorScheme
)
from src.nhai_lidar_iri.visualization import OverlayViewer, ViewerConfig


# Sensor configuration
SENSOR_CONFIG = {
    'top': {
        'lidar_topic': '/lidar_128_top/points',
        'camera_topic': '/camera1/image_raw/compressed',
        'camera_info_topic': '/camera1/image_raw/camera_info',
        'name': 'TOP (Lidar + Camera1)'
    },
    'front': {
        'lidar_topic': '/lidar_128/points',
        'camera_topic': '/camera2/image_raw/compressed',
        'camera_info_topic': '/camera2/image_raw/camera_info',
        'name': 'FRONT (Lidar + Camera2)'
    }
}


def load_calibration(rosbag_path, sensor, calibration_dir=None):
    """
    Load camera intrinsics and LiDAR-camera extrinsics.
    
    Args:
        rosbag_path: Path to ROSbag file
        sensor: Sensor pair ('top' or 'front')
        calibration_dir: Optional calibration directory path
        
    Returns:
        Tuple of (intrinsics, extrinsics)
    """
    print(f"\n{'='*70}")
    print(f"Loading Calibration for {SENSOR_CONFIG[sensor]['name']}")
    print(f"{'='*70}")
    
    # Determine calibration directory
    if calibration_dir is None:
        # Default: calibration/ in same directory as rosbag
        rosbag_path_obj = Path(rosbag_path)
        calibration_dir = rosbag_path_obj.parent / "calibration"
    else:
        calibration_dir = Path(calibration_dir)
    
    if not calibration_dir.exists():
        print(f"ERROR: Calibration directory not found: {calibration_dir}")
        print(f"Please ensure calibration files exist or use --calibration-dir")
        sys.exit(1)
    
    print(f"Calibration directory: {calibration_dir}")
    
    # Extract camera intrinsics from ROSbag
    print(f"\nExtracting camera intrinsics...")
    camera_info_topic = SENSOR_CONFIG[sensor]['camera_info_topic']
    
    try:
        with IntrinsicExtractor(rosbag_path) as extractor:
            intrinsics = extractor.extract(camera_info_topic)
            
        if intrinsics is None:
            print(f"ERROR: Failed to extract camera intrinsics from {camera_info_topic}")
            sys.exit(1)
            
        print(f"  ✓ Resolution: {intrinsics.width}x{intrinsics.height}")
        print(f"  ✓ Focal length: fx={intrinsics.fx:.1f}, fy={intrinsics.fy:.1f}")
        print(f"  ✓ Principal point: cx={intrinsics.cx:.1f}, cy={intrinsics.cy:.1f}")
        
    except Exception as e:
        print(f"ERROR: Failed to extract intrinsics: {e}")
        sys.exit(1)
    
    # Load extrinsic transformations
    print(f"\nLoading extrinsic transformations...")
    
    try:
        extrinsic_loader = ExtrinsicLoader(calibration_dir)
        
        if sensor == 'top':
            extrinsics = extrinsic_loader.load_top_pair()
        else:  # front
            extrinsics = extrinsic_loader.load_front_pair()
            
        print(f"  ✓ Transform: {extrinsics.source_frame} → {extrinsics.target_frame}")
        
    except Exception as e:
        print(f"ERROR: Failed to load extrinsics: {e}")
        sys.exit(1)
    
    print(f"\n{'='*70}")
    print("Calibration loaded successfully!")
    print(f"{'='*70}\n")
    
    return intrinsics, extrinsics


def interactive_mode(args):
    """Run interactive overlay viewer."""
    print(f"\n{'='*70}")
    print("Interactive LiDAR-Camera Overlay Viewer")
    print(f"{'='*70}")
    print(f"ROSbag: {args.rosbag}")
    print(f"Sensor: {SENSOR_CONFIG[args.sensor]['name']}")
    
    # Load calibration
    intrinsics, extrinsics = load_calibration(
        args.rosbag,
        args.sensor,
        args.calibration_dir
    )
    
    # Create projection pipeline
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(intrinsics, extrinsics)
    
    # Parse color scheme
    try:
        colorscheme = ColorScheme(args.colorscheme)
    except ValueError:
        print(f"ERROR: Invalid color scheme '{args.colorscheme}'")
        print(f"Valid options: {[s.value for s in ColorScheme]}")
        sys.exit(1)
    
    # Configure viewer
    viewer_config = ViewerConfig(
        initial_colorscheme=colorscheme,
        initial_point_size=args.point_size,
        initial_opacity=args.opacity,
        auto_depth_range=True
    )
    
    viewer = OverlayViewer(projector, viewer_config)
    
    # Get topics
    lidar_topic = SENSOR_CONFIG[args.sensor]['lidar_topic']
    camera_topic = SENSOR_CONFIG[args.sensor]['camera_topic']
    
    print("\n" + "="*70)
    print("Keyboard Controls:")
    print("="*70)
    print("  SPACE     - Play/Pause")
    print("  n/N       - Next frame")
    print("  p/P       - Previous frame")
    print("  o/O       - Toggle overlay on/off")
    print("  c/C       - Cycle color scheme")
    print("  +/-       - Increase/Decrease point size")
    print("  [/]       - Decrease/Increase opacity")
    print("  s/S       - Save current frame")
    print("  h/H       - Show help")
    print("  q/Q/ESC   - Quit")
    print("="*70 + "\n")
    
    # Start viewer
    try:
        viewer.view_from_rosbag(
            rosbag_path=args.rosbag,
            lidar_topic=lidar_topic,
            camera_topic=camera_topic,
            start_time=args.start_time,
            end_time=args.end_time,
            max_frames=args.max_frames,
            auto_play=False
        )
        print("\nViewer closed.")
        
    except KeyboardInterrupt:
        print("\n\nInterrupted by user.")
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


def save_mode(args):
    """Generate and save overlay frames."""
    print(f"\n{'='*70}")
    print("Batch Overlay Generation Mode")
    print(f"{'='*70}")
    print(f"ROSbag: {args.rosbag}")
    print(f"Sensor: {SENSOR_CONFIG[args.sensor]['name']}")
    print(f"Output: {args.output_dir}")
    
    # Load calibration
    intrinsics, extrinsics = load_calibration(
        args.rosbag,
        args.sensor,
        args.calibration_dir
    )
    
    # Create projection pipeline
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(intrinsics, extrinsics)
    
    # Parse color scheme
    try:
        colorscheme = ColorScheme(args.colorscheme)
    except ValueError:
        print(f"ERROR: Invalid color scheme '{args.colorscheme}'")
        print(f"Valid options: {[s.value for s in ColorScheme]}")
        sys.exit(1)
    
    # Configure batch generator
    batch_config = BatchConfig(
        output_dir=Path(args.output_dir),
        colorscheme=colorscheme,
        point_size=args.point_size,
        opacity=args.opacity,
        image_format='jpg',
        image_quality=95,
        save_metadata=True
    )
    
    generator = BatchOverlayGenerator(projector, batch_config)
    
    # Get topics
    lidar_topic = SENSOR_CONFIG[args.sensor]['lidar_topic']
    camera_topic = SENSOR_CONFIG[args.sensor]['camera_topic']
    
    print("\nGenerating overlays...\n")
    
    # Generate overlays
    try:
        stats = generator.generate_from_rosbag(
            rosbag_path=args.rosbag,
            lidar_topic=lidar_topic,
            camera_topic=camera_topic,
            sensor_pair=args.sensor,
            start_time=args.start_time,
            end_time=args.end_time,
            max_frames=args.max_frames,
            verbose=True
        )
        
        print(f"\n{'='*70}")
        print("Generation Complete!")
        print(f"{'='*70}")
        print(f"Output directory: {stats['output_directory']}")
        print(f"Successful frames: {stats['successful_frames']}/{stats['total_frames']}")
        print(f"{'='*70}\n")
        
    except KeyboardInterrupt:
        print("\n\nInterrupted by user.")
    except Exception as e:
        print(f"\nERROR: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser(
        description="Overlay LiDAR points onto camera images from ROSbag",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Interactive viewer for top sensor
  python overlay_lidar_on_image.py data.db3 --sensor top
  
  # Save overlays to directory
  python overlay_lidar_on_image.py data.db3 --sensor front --save --output-dir overlays/
  
  # Process first 10 seconds with custom settings
  python overlay_lidar_on_image.py data.db3 --sensor top --end-time 10 --colorscheme jet --point-size 5
  
  # Save 100 frames starting at 5 seconds
  python overlay_lidar_on_image.py data.db3 --sensor top --save --start-time 5 --max-frames 100
        """
    )
    
    # Required arguments
    parser.add_argument(
        'rosbag',
        help='Path to ROSbag file (.db3)'
    )
    
    parser.add_argument(
        '--sensor',
        choices=['top', 'front'],
        required=True,
        help='Sensor pair to use (top: lidar_128_top + camera1, front: lidar_128 + camera2)'
    )
    
    # Mode selection
    parser.add_argument(
        '--save',
        action='store_true',
        help='Save overlay frames to disk instead of interactive viewing'
    )
    
    # Output options
    parser.add_argument(
        '--output-dir',
        default='overlay_output',
        help='Output directory for saved frames (default: overlay_output)'
    )
    
    # Calibration options
    parser.add_argument(
        '--calibration-dir',
        help='Path to calibration directory (default: <rosbag_dir>/calibration)'
    )
    
    # Time range options
    parser.add_argument(
        '--start-time',
        type=float,
        help='Start time in seconds'
    )
    
    parser.add_argument(
        '--end-time',
        type=float,
        help='End time in seconds'
    )
    
    parser.add_argument(
        '--max-frames',
        type=int,
        help='Maximum number of frames to process'
    )
    
    # Visualization options
    parser.add_argument(
        '--colorscheme',
        default='turbo',
        help='Color scheme for depth visualization (turbo, jet, viridis, plasma, hot, rainbow, distance)'
    )
    
    parser.add_argument(
        '--point-size',
        type=int,
        default=3,
        help='Size of rendered points in pixels (default: 3)'
    )
    
    parser.add_argument(
        '--opacity',
        type=float,
        default=0.8,
        help='Overlay opacity 0.0-1.0 (default: 0.8)'
    )
    
    args = parser.parse_args()
    
    # Validate ROSbag exists
    if not Path(args.rosbag).exists():
        print(f"ERROR: ROSbag file not found: {args.rosbag}")
        sys.exit(1)
    
    # Run appropriate mode
    if args.save:
        save_mode(args)
    else:
        interactive_mode(args)


if __name__ == "__main__":
    main()
