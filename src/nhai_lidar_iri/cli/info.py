"""
Display ROSBag information and metadata.

This script provides detailed information about ROS2 bag files including
topics, message counts, duration, and sensor configurations.
"""

import argparse
import logging
import sys
from pathlib import Path

from nhai_lidar_iri.extraction import ROSBagReader


def setup_logging(verbose: bool = False) -> None:
    """Setup logging configuration."""
    level = logging.DEBUG if verbose else logging.INFO
    logging.basicConfig(
        level=level,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )


def main() -> None:
    """Main entry point for the info command."""
    parser = argparse.ArgumentParser(
        description="Display ROSBag information for NHAI Lidar IRI processing",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Show basic bag information
  nhai-info /path/to/bag

  # Show detailed topic list
  nhai-info /path/to/bag --topics

  # Show sensor-specific topics
  nhai-info /path/to/bag --sensors

  # Show everything with debug logging
  nhai-info /path/to/bag --detailed -v
        """
    )
    parser.add_argument(
        "rosbag_path",
        type=str,
        help="Path to the ROS2 bag file or directory",
    )
    parser.add_argument(
        "--topics",
        action="store_true",
        help="List all available topics with details",
    )
    parser.add_argument(
        "--sensors",
        action="store_true",
        help="Show sensor topics organized by type",
    )
    parser.add_argument(
        "--detailed",
        action="store_true",
        help="Show all information (topics + sensors)",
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
        # Create reader and get bag info
        with ROSBagReader(args.rosbag_path) as reader:
            bag_info = reader.get_bag_info()
            
            # Display basic information
            print("=" * 70)
            print("NHAI Lidar IRI - ROSBag Information")
            print("=" * 70)
            print()
            print(f"Path:        {bag_info.path}")
            print(f"Duration:    {bag_info.duration_sec:.2f} seconds")
            print(f"Start Time:  {bag_info.start_time_sec:.3f} sec")
            print(f"End Time:    {bag_info.end_time_sec:.3f} sec")
            print(f"Messages:    {bag_info.message_count:,}")
            print(f"Storage:     {bag_info.storage_id}")
            print(f"Topics:      {len(bag_info.topics)}")
            print()
            
            # Show topics if requested
            if args.topics or args.detailed:
                print("-" * 70)
                print("TOPICS")
                print("-" * 70)
                for topic in bag_info.topics:
                    print(f"  {topic.name}")
                    print(f"    Type:     {topic.msg_type}")
                    print(f"    Count:    {topic.msg_count:,}")
                    print(f"    Format:   {topic.serialization_format}")
                    print()
            
            # Show sensor breakdown if requested
            if args.sensors or args.detailed:
                sensors = reader.get_sensor_topics()
                print("-" * 70)
                print("SENSOR TOPICS")
                print("-" * 70)
                
                for sensor_type, topics in sensors.items():
                    if topics:
                        print(f"\n{sensor_type.upper()}:")
                        for topic_name in topics:
                            topic_info = reader.get_topic_info(topic_name)
                            print(f"  {topic_name}")
                            print(f"    Type:  {topic_info.msg_type}")
                            print(f"    Count: {topic_info.msg_count:,}")
                
                # Check for expected sensors
                print("\n" + "-" * 70)
                print("EXPECTED SENSORS CHECK")
                print("-" * 70)
                expected = {
                    "Lidar (Top)": "/lidar_128_top/points",
                    "Lidar (Front)": "/lidar_128/points",
                    "Camera (Top)": "/camera1/image_raw/compressed",
                    "Camera (Front)": "/camera2/image_raw/compressed",
                    "Camera Info (Top)": "/camera1/camera_info",
                    "Camera Info (Front)": "/camera2/camera_info",
                    "IMU": "/imu/data",
                    "GNSS": "/gnss/fix",
                }
                
                all_topics = reader.get_topics()
                for name, topic in expected.items():
                    status = "✓" if topic in all_topics else "✗"
                    print(f"  {status} {name:20s} {topic}")
            
            print()
            print("=" * 70)
            
    except ImportError as e:
        logger.error(f"Failed to import required modules: {e}")
        logger.error("Make sure ROS2 is installed and sourced:")
        logger.error("  source /opt/ros/humble/setup.bash")
        sys.exit(1)
    except FileNotFoundError as e:
        logger.error(str(e))
        sys.exit(1)
    except Exception as e:
        logger.error(f"Error reading bag: {e}")
        if args.verbose:
            logger.exception("Full traceback:")
        sys.exit(1)


if __name__ == "__main__":
    main()
