"""
Visualize sensor data from ROSBags.

This script provides interactive visualization of camera and lidar data
directly from ROS2 bag files without extraction.
"""

import argparse
import logging
import sys

from nhai_lidar_iri.visualization import ROSBagViewer


def setup_logging(verbose: bool = False) -> None:
    """Setup logging configuration."""
    level = logging.DEBUG if verbose else logging.INFO
    logging.basicConfig(
        level=level,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )


def main() -> None:
    """Main entry point for the view command."""
    parser = argparse.ArgumentParser(
        description="Visualize sensor data from ROSBags",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # View a camera stream
  nhai-view /path/to/bag --camera /camera1/image_raw/compressed

  # View a lidar point cloud
  nhai-view /path/to/bag --lidar /lidar_128/points

  # View multiple cameras simultaneously
  nhai-view /path/to/bag --cameras /camera1/image_raw/compressed /camera2/image_raw/compressed

  # Skip frames for faster playback
  nhai-view /path/to/bag --camera /camera1/image_raw/compressed --skip 10

Controls:
  Camera view:
    SPACE - Pause/Resume
    N - Next frame (when paused)
    Q - Quit
  
  Point cloud view:
    SPACE - Next frame
    Q - Quit
    Mouse - Rotate/Pan/Zoom view
        """
    )
    parser.add_argument(
        "rosbag_path",
        type=str,
        help="Path to the ROS2 bag file or directory",
    )
    parser.add_argument(
        "--camera",
        type=str,
        help="View a single camera topic",
    )
    parser.add_argument(
        "--cameras",
        nargs="+",
        help="View multiple camera topics simultaneously",
    )
    parser.add_argument(
        "--lidar",
        type=str,
        help="View a lidar point cloud topic",
    )
    parser.add_argument(
        "--skip",
        type=int,
        default=1,
        help="Skip every N frames for faster playback (default: 1, no skip)",
    )
    parser.add_argument(
        "--point-size",
        type=float,
        default=1.0,
        help="Point size for point cloud rendering (default: 1.0)",
    )
    parser.add_argument(
        "--save",
        type=str,
        help="Save frames to directory instead of displaying (use when GUI is not available)",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        help="Maximum number of frames to save (default: all)",
    )
    parser.add_argument(
        "--start-time",
        type=float,
        help="Start time in seconds from bag start",
    )
    parser.add_argument(
        "--end-time",
        type=float,
        help="End time in seconds from bag start",
    )
    parser.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Enable verbose logging",
    )

    args = parser.parse_args()
    setup_logging(args.verbose)
    logger = logging.getLogger(__name__)

    try:
        from pathlib import Path
        viewer = ROSBagViewer(args.rosbag_path)
        
        if args.camera:
            save_dir = Path(args.save) if args.save else None
            viewer.view_camera(
                args.camera, 
                skip_frames=args.skip,
                save_dir=save_dir,
                max_frames=args.max_frames,
                start_time=args.start_time,
                end_time=args.end_time
            )
        elif args.cameras:
            if args.save:
                logger.warning("--save option not supported for multi-camera view yet")
            viewer.view_multi_camera(args.cameras, skip_frames=args.skip)
        elif args.lidar:
            save_dir = Path(args.save) if args.save else None
            viewer.view_pointcloud(
                args.lidar, 
                skip_frames=args.skip,
                point_size=args.point_size,
                save_dir=save_dir,
                max_frames=args.max_frames,
                start_time=args.start_time,
                end_time=args.end_time
            )
        else:
            logger.error("Please specify --camera, --cameras, or --lidar")
            logger.info("Use --help for usage information")
            sys.exit(1)
    
    except ImportError as e:
        logger.error(f"Missing required dependencies: {e}")
        if "rosbag2" in str(e).lower():
            logger.error("Make sure ROS2 is installed and sourced:")
            logger.error("  source /opt/ros/humble/setup.bash")
        elif "cv2" in str(e).lower() or "opencv" in str(e).lower():
            logger.error("OpenCV is required for camera visualization")
        elif "open3d" in str(e).lower():
            logger.error("Open3D is required for point cloud visualization")
            logger.error("  pip install open3d")
        sys.exit(1)
    except FileNotFoundError as e:
        logger.error(str(e))
        sys.exit(1)
    except KeyboardInterrupt:
        logger.info("\nInterrupted by user")
        sys.exit(0)
    except Exception as e:
        logger.error(f"Error: {e}")
        if args.verbose:
            logger.exception("Full traceback:")
        sys.exit(1)


if __name__ == "__main__":
    main()
