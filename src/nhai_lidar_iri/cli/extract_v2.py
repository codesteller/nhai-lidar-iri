"""
Extract data from ROSBags.

This script extracts Lidar point clouds, camera images, IMU data, and GNSS data
from ROS2 bag files for offline processing.
"""

import argparse
import logging
from pathlib import Path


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

    logger.info(f"NHAI Lidar IRI - Data Extraction v{__version__}")
    logger.info(f"ROSBag path: {args.rosbag_path}")
    logger.info(f"Output directory: {args.output}")

    # TODO: Implement extraction logic
    logger.warning("Extract functionality not yet implemented")
    logger.info("This feature will be implemented in task 1.2")


if __name__ == "__main__":
    main()
