#!/usr/bin/env python3
"""Quick test to save a few frames from camera."""

from pathlib import Path
from nhai_lidar_iri.visualization import ROSBagViewer

bag_path = "NHAI_rosbags/rosbag2_2026_01_14-14_51_24/"
save_dir = Path("test_frames")

print(f"Testing frame saving to: {save_dir}")
print("This will save 5 frames with skip=50...")

viewer = ROSBagViewer(bag_path)
viewer.view_camera(
    topic="/camera1/image_raw/compressed",
    skip_frames=50,
    save_dir=save_dir,
    max_frames=5
)

print("\nDone! Checking saved frames...")
if save_dir.exists():
    frames = list(save_dir.glob("*.jpg"))
    print(f"Saved {len(frames)} frames:")
    for f in sorted(frames):
        print(f"  - {f.name} ({f.stat().st_size / 1024:.1f} KB)")
else:
    print("ERROR: Save directory not created!")
