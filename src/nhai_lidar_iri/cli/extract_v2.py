"""
Extract data from ROSBags.

This script extracts Lidar point clouds, camera images, IMU data, and GNSS data
from ROS2 bag files for offline processing.
"""

import argparse
import logging
from pathlib import Path

from nhai_lidar_iri.extraction.timeseries_extractor import extract_timeseries_data


def setup_logging(verbose: bool = False) -> None:
    """Setup logging configuration."""
    level = logging.DEBUG if verbose else logging.INFO
    logging.basicConfig(
        level=level,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )


def main() -> None:
    """Main entry point for the extract command."""
    parser = argparse.ArgumentParser(
        description="Extract data from ROSBags for NHAI Lidar IRI processing"
    )
    parser.add_argument(
        "rosbag_path",
        type=str,
        help="Path to the ROS2 bag file or directory",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=str,
        default="extracted_data",
        help="Output directory for extracted data (default: extracted_data)",
    )
    parser.add_argument(
        "-t",
        "--topics",
        nargs="+",
        help="Specific topics to extract (default: all supported topics)",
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
        "--decimation",
        type=int,
        default=1,
        help="Extract every Nth frame (default: 1, no decimation)",
    )
    parser.add_argument(
        "--format",
        choices=["pcd", "npy", "both"],
        default="both",
        help="Point cloud output format (default: both)",
    )
    parser.add_argument(
        "--imu-topic",
        type=str,
        default="/imu/data",
        help="IMU topic name (default: /imu/data)",
    )
    parser.add_argument(
        "--gnss-topic",
        type=str,
        default="/gnss/fix",
        help="GNSS topic name (default: /gnss/fix)",
    )
    parser.add_argument(
        "--skip-imu",
        action="store_true",
        help="Skip IMU extraction",
    )
    parser.add_argument(
        "--skip-gnss",
        action="store_true",
        help="Skip GNSS extraction",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Show what would be extracted without actually extracting",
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

    logger.info("NHAI Lidar IRI - Data Extraction")
    logger.info(f"ROSBag path: {args.rosbag_path}")
    logger.info(f"Output directory: {args.output}")

    # Validate rosbag path
    rosbag_path = Path(args.rosbag_path)
    if not rosbag_path.exists():
        logger.error(f"ROSBag path does not exist: {rosbag_path}")
        return

    # Create output directory structure: data/{rosbag_name}_ext/
    output_dir = Path(args.output)
    rosbag_name = rosbag_path.name
    extract_dir = output_dir / f"{rosbag_name}_ext"
    extract_dir.mkdir(parents=True, exist_ok=True)
    
    logger.info(f"Extraction directory: {extract_dir}")

    # Dry run mode
    if args.dry_run:
        logger.info("DRY RUN MODE - No data will be extracted")
        logger.info(f"Would extract to: {extract_dir}")
        logger.info(f"Time window: {args.start_time or 0.0:.2f}s to {args.end_time or 'end'}s")
        logger.info(f"IMU topic: {args.imu_topic} (skip={args.skip_imu})")
        logger.info(f"GNSS topic: {args.gnss_topic} (skip={args.skip_gnss})")
        return

    # Extract time-series data (IMU, GNSS) to HDF5
    hdf5_path = extract_dir / "rosbag_data.h5"
    
    try:
        stats = extract_timeseries_data(
            bag_path=str(rosbag_path),
            output_path=hdf5_path,
            imu_topic=args.imu_topic,
            gnss_topic=args.gnss_topic,
            extract_imu=not args.skip_imu,
            extract_gnss=not args.skip_gnss,
            start_time=args.start_time,
            end_time=args.end_time,
        )
        
        logger.info("=" * 60)
        logger.info("EXTRACTION COMPLETE")
        logger.info("=" * 60)
        
        if 'imu' in stats and 'error' not in stats['imu']:
            imu = stats['imu']
            logger.info(f"IMU: {imu['count']} messages, "
                       f"{imu['duration_sec']:.2f}s, {imu['rate_hz']:.1f} Hz")
        
        if 'gnss' in stats and 'error' not in stats['gnss']:
            gnss = stats['gnss']
            logger.info(f"GNSS: {gnss['count']} messages, "
                       f"{gnss['duration_sec']:.2f}s, {gnss['rate_hz']:.1f} Hz")
        
        logger.info(f"HDF5 file: {hdf5_path}")
        logger.info("=" * 60)
        
    except Exception as e:
        logger.error(f"Extraction failed: {e}")
        import traceback
        logger.debug(traceback.format_exc())
        return


if __name__ == "__main__":
    main()
