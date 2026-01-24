#!/usr/bin/env python3
"""Debug test for pointcloud saving."""

from pathlib import Path
from nhai_lidar_iri.visualization import ROSBagViewer
import logging

logging.basicConfig(level=logging.DEBUG)

bag_path = "NHAI_rosbags/rosbag2_2026_01_14-14_51_24/"
save_dir = Path("debug_lidar")

print(f"Testing pointcloud saving to: {save_dir}")
viewer = ROSBagViewer(bag_path)
viewer.view_pointcloud(
    topic="/lidar_128/points",
    skip_frames=50,
    save_dir=save_dir,
    max_frames=3
)

print("\nChecking results...")
if save_dir.exists():
    files = list(save_dir.glob("*.ply"))
    print(f"Saved {len(files)} files")
    for f in files:
        print(f"  {f.name}")
else:
    print("ERROR: Directory not created!")
