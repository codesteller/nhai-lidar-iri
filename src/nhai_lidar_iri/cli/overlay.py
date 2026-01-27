#!/usr/bin/env python3
"""
CLI command for LiDAR-camera overlay visualization and generation.

Usage:
    nhai-overlay view <rosbag> --sensor {top,front} [options]
    nhai-overlay generate <rosbag> --sensor {top,front} [options]
    nhai-overlay validate <rosbag> --sensor {top,front} [options]
"""

import argparse
import sys
from pathlib import Path
from typing import Optional

from ..calibration.camera_intrinsics import CameraIntrinsics, ExtrinsicTransform
from ..calibration.intrinsic_extractor import IntrinsicExtractor
from ..calibration.extrinsic_loader import load_top_pair, load_front_pair
from ..calibration.camera_model import PinholeCamera
from ..calibration.lidar_projector import LidarProjector
from ..calibration.depth_colorizer import ColorScheme
from ..calibration.batch_generator import BatchOverlayGenerator, BatchConfig
from ..visualization.overlay_viewer import OverlayViewer, ViewerConfig


# Topic mappings for sensor pairs
SENSOR_TOPICS = {
    'top': {
        'lidar': '/lidar_128_top/points',
        'camera': '/camera1/image_raw/compressed',
        'camera_info': '/camera1/camera_info'
    },
    'front': {
        'lidar': '/lidar_128/points',
        'camera': '/camera2/image_raw/compressed',
        'camera_info': '/camera2/camera_info'
    }
}


def load_calibration(
    rosbag_path: str,
    sensor: str,
    calibration_dir: Optional[str] = None
) -> tuple[CameraIntrinsics, ExtrinsicTransform]:
    """
    Load camera intrinsics and lidar-camera extrinsics.
    
    Args:
        rosbag_path: Path to ROSbag file
        sensor: Sensor pair name ('top' or 'front')
        calibration_dir: Optional path to calibration files directory
        
    Returns:
        Tuple of (intrinsics, extrinsics)
    """
    # Default calibration directory
    if calibration_dir is None:
        # Assume calibration/ directory in project root
        rosbag_path_obj = Path(rosbag_path)
        project_root = rosbag_path_obj.parent
        calibration_dir = project_root / "calibration"
        
    calibration_path = Path(calibration_dir)
    
    if not calibration_path.exists():
        raise FileNotFoundError(
            f"Calibration directory not found: {calibration_path}\n"
            f"Please provide --calibration-dir or ensure calibration/ exists"
        )
    
    # Load intrinsics from rosbag
    print(f"Loading camera intrinsics from {rosbag_path}...")
    camera_info_topic = SENSOR_TOPICS[sensor]['camera_info']
    
    with IntrinsicExtractor(rosbag_path) as extractor:
        intrinsics = extractor.extract(camera_info_topic)
        
    if intrinsics is None:
        raise ValueError(f"Failed to extract intrinsics from {camera_info_topic}")
        
    print(f"  Resolution: {intrinsics.width}x{intrinsics.height}")
    print(f"  Focal length: fx={intrinsics.fx:.1f}, fy={intrinsics.fy:.1f}")
    
    # Load extrinsics from calibration files
    print(f"Loading extrinsics from {calibration_path}...")
    
    if sensor == 'top':
        lidar_extrinsics, camera_extrinsics = load_top_pair(calibration_path)
    else:  # front
        lidar_extrinsics, camera_extrinsics = load_front_pair(calibration_path)
        
    print(f"  Lidar frame: {lidar_extrinsics.source_frame} -> {lidar_extrinsics.target_frame}")
    print(f"  Camera frame: {camera_extrinsics.source_frame} -> {camera_extrinsics.target_frame}")
    
    return intrinsics, lidar_extrinsics


def view_mode(args: argparse.Namespace) -> int:
    """
    Interactive viewer mode.
    
    Args:
        args: Parsed command line arguments
        
    Returns:
        Exit code
    """
    print(f"\n=== LiDAR-Camera Overlay Viewer ===")
    print(f"ROSbag: {args.rosbag}")
    print(f"Sensor: {args.sensor}")
    
    # Load calibration
    try:
        intrinsics, extrinsics = load_calibration(
            args.rosbag,
            args.sensor,
            args.calibration_dir
        )
    except Exception as e:
        print(f"Error loading calibration: {e}", file=sys.stderr)
        return 1
        
    # Create camera model and projector
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(extrinsics, camera)
    
    # Configure viewer
    try:
        colorscheme = ColorScheme(args.colorscheme)
    except ValueError:
        print(f"Invalid color scheme: {args.colorscheme}", file=sys.stderr)
        print(f"Valid schemes: {[s.value for s in ColorScheme]}", file=sys.stderr)
        return 1
        
    viewer_config = ViewerConfig(
        initial_colorscheme=colorscheme,
        initial_point_size=args.point_size,
        initial_opacity=args.opacity,
        auto_depth_range=not args.manual_depth,
        min_depth=args.min_depth,
        max_depth=args.max_depth
    )
    
    viewer = OverlayViewer(projector, viewer_config)
    
    # Get topics
    lidar_topic = SENSOR_TOPICS[args.sensor]['lidar']
    camera_topic = SENSOR_TOPICS[args.sensor]['camera']
    
    # View from rosbag
    try:
        viewer.view_from_rosbag(
            rosbag_path=args.rosbag,
            lidar_topic=lidar_topic,
            camera_topic=camera_topic,
            start_time=args.start_time,
            end_time=args.end_time,
            max_frames=args.max_frames,
            auto_play=args.auto_play
        )
    except KeyboardInterrupt:
        print("\nViewer interrupted by user")
        return 0
    except Exception as e:
        print(f"Error during viewing: {e}", file=sys.stderr)
        return 1
        
    return 0


def generate_mode(args: argparse.Namespace) -> int:
    """
    Batch generation mode.
    
    Args:
        args: Parsed command line arguments
        
    Returns:
        Exit code
    """
    print(f"\n=== LiDAR-Camera Overlay Generator ===")
    print(f"ROSbag: {args.rosbag}")
    print(f"Sensor: {args.sensor}")
    print(f"Output: {args.output_dir}")
    
    # Load calibration
    try:
        intrinsics, extrinsics = load_calibration(
            args.rosbag,
            args.sensor,
            args.calibration_dir
        )
    except Exception as e:
        print(f"Error loading calibration: {e}", file=sys.stderr)
        return 1
        
    # Create camera model and projector
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(extrinsics, camera)
    
    # Configure batch generator
    try:
        colorscheme = ColorScheme(args.colorscheme)
    except ValueError:
        print(f"Invalid color scheme: {args.colorscheme}", file=sys.stderr)
        print(f"Valid schemes: {[s.value for s in ColorScheme]}", file=sys.stderr)
        return 1
        
    batch_config = BatchConfig(
        output_dir=Path(args.output_dir),
        colorscheme=colorscheme,
        point_size=args.point_size,
        opacity=args.opacity,
        auto_depth_range=not args.manual_depth,
        min_depth=args.min_depth,
        max_depth=args.max_depth,
        image_format=args.format,
        image_quality=args.quality,
        create_subdirs=True
    )
    
    generator = BatchOverlayGenerator(projector, batch_config)
    
    # Get topics
    lidar_topic = SENSOR_TOPICS[args.sensor]['lidar']
    camera_topic = SENSOR_TOPICS[args.sensor]['camera']
    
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
        
        print(f"\nGeneration complete!")
        print(f"Output directory: {stats['output_directory']}")
        
        return 0
        
    except KeyboardInterrupt:
        print("\nGeneration interrupted by user")
        return 1
    except Exception as e:
        print(f"Error during generation: {e}", file=sys.stderr)
        import traceback
        traceback.print_exc()
        return 1


def validate_mode(args: argparse.Namespace) -> int:
    """
    Calibration validation mode.
    
    Args:
        args: Parsed command line arguments
        
    Returns:
        Exit code
    """
    print(f"\n=== Calibration Validation ===")
    print(f"ROSbag: {args.rosbag}")
    print(f"Sensor: {args.sensor}")
    
    # Load calibration
    try:
        intrinsics, extrinsics = load_calibration(
            args.rosbag,
            args.sensor,
            args.calibration_dir
        )
    except Exception as e:
        print(f"Error loading calibration: {e}", file=sys.stderr)
        return 1
        
    # Create camera model and projector
    camera = PinholeCamera(intrinsics)
    projector = LidarProjector(extrinsics, camera)
    
    # Load sample data for validation
    from ..extraction.rosbag_reader import ROSBagReader
    from ..extraction.message_reader import (
        deserialize_ros_message,
        pointcloud2_to_array
    )
    
    lidar_topic = SENSOR_TOPICS[args.sensor]['lidar']
    camera_topic = SENSOR_TOPICS[args.sensor]['camera']
    
    print(f"\nLoading sample frames...")
    
    point_clouds = []
    
    try:
        with ROSBagReader(args.rosbag) as reader:
            # Load limited number of frames
            for msg_data in reader.read_messages(
                [lidar_topic],
                start_time=args.start_time,
                end_time=args.end_time
            ):
                if len(point_clouds) >= args.max_frames:
                    break
                    
                # Deserialize and convert point cloud
                msg = deserialize_ros_message(msg_data.message, msg_data.msg_type)
                points, _ = pointcloud2_to_array(msg)
                if points is not None:
                    point_clouds.append(points)
                    
        print(f"Loaded {len(point_clouds)} point clouds")
        
        # Calculate projection statistics
        from ..calibration.batch_generator import BatchOverlayGenerator
        
        batch_config = BatchConfig(output_dir=Path("/tmp"))
        generator = BatchOverlayGenerator(projector, batch_config)
        
        stats = generator.estimate_projection_stats(point_clouds, verbose=True)
        
        # Validation criteria
        print(f"\n=== Validation Results ===")
        
        projection_rate = stats['projection_rate']
        if projection_rate < 0.05:
            print(f"⚠ WARNING: Low projection rate ({projection_rate:.1%})")
            print(f"  This may indicate calibration issues")
            result = "QUESTIONABLE"
        elif projection_rate < 0.15:
            print(f"✓ Acceptable projection rate ({projection_rate:.1%})")
            result = "ACCEPTABLE"
        else:
            print(f"✓ Good projection rate ({projection_rate:.1%})")
            result = "GOOD"
            
        print(f"\nCalibration quality: {result}")
        
        return 0 if projection_rate >= 0.05 else 1
        
    except Exception as e:
        print(f"Error during validation: {e}", file=sys.stderr)
        import traceback
        traceback.print_exc()
        return 1


def main():
    """Main entry point for nhai-overlay CLI."""
    parser = argparse.ArgumentParser(
        description="LiDAR-Camera overlay visualization and generation tool",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # View overlays interactively
  nhai-overlay view data.db3 --sensor top
  
  # Generate overlay images
  nhai-overlay generate data.db3 --sensor front --output-dir overlays/
  
  # Validate calibration
  nhai-overlay validate data.db3 --sensor top --max-frames 100
  
  # Custom color scheme and point size
  nhai-overlay view data.db3 --sensor top --colorscheme jet --point-size 5
  
  # Time range filtering
  nhai-overlay generate data.db3 --sensor front --start-time 10 --end-time 20
        """
    )
    
    subparsers = parser.add_subparsers(dest='mode', help='Operation mode')
    
    # Common arguments for all modes
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('rosbag', help='Path to ROSbag file')
    common.add_argument(
        '--sensor',
        choices=['top', 'front'],
        required=True,
        help='Sensor pair to use'
    )
    common.add_argument(
        '--calibration-dir',
        help='Path to calibration directory (default: <rosbag_dir>/calibration)'
    )
    common.add_argument(
        '--start-time',
        type=float,
        help='Start time in seconds'
    )
    common.add_argument(
        '--end-time',
        type=float,
        help='End time in seconds'
    )
    common.add_argument(
        '--max-frames',
        type=int,
        help='Maximum number of frames to process'
    )
    common.add_argument(
        '--colorscheme',
        default='turbo',
        help='Color scheme (turbo, jet, viridis, plasma)'
    )
    common.add_argument(
        '--point-size',
        type=int,
        default=3,
        help='Point size for rendering (1-10)'
    )
    common.add_argument(
        '--opacity',
        type=float,
        default=0.8,
        help='Overlay opacity (0.0-1.0)'
    )
    common.add_argument(
        '--manual-depth',
        action='store_true',
        help='Use manual depth range instead of auto'
    )
    common.add_argument(
        '--min-depth',
        type=float,
        default=0.0,
        help='Minimum depth for colorization (meters)'
    )
    common.add_argument(
        '--max-depth',
        type=float,
        default=100.0,
        help='Maximum depth for colorization (meters)'
    )
    
    # View mode
    view_parser = subparsers.add_parser(
        'view',
        parents=[common],
        help='Interactive overlay viewer'
    )
    view_parser.add_argument(
        '--auto-play',
        action='store_true',
        help='Start in auto-play mode'
    )
    
    # Generate mode
    gen_parser = subparsers.add_parser(
        'generate',
        parents=[common],
        help='Batch overlay generation'
    )
    gen_parser.add_argument(
        '--output-dir',
        '-o',
        required=True,
        help='Output directory for overlay images'
    )
    gen_parser.add_argument(
        '--format',
        choices=['jpg', 'png'],
        default='jpg',
        help='Output image format'
    )
    gen_parser.add_argument(
        '--quality',
        type=int,
        default=95,
        help='JPEG quality (1-100)'
    )
    
    # Validate mode
    val_parser = subparsers.add_parser(
        'validate',
        parents=[common],
        help='Calibration validation'
    )
    val_parser.set_defaults(max_frames=100)
    
    args = parser.parse_args()
    
    if not args.mode:
        parser.print_help()
        return 1
        
    # Execute appropriate mode
    if args.mode == 'view':
        return view_mode(args)
    elif args.mode == 'generate':
        return generate_mode(args)
    elif args.mode == 'validate':
        return validate_mode(args)
    else:
        parser.print_help()
        return 1


if __name__ == '__main__':
    sys.exit(main())
