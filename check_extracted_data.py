#!/usr/bin/env python3
"""Quick script to check extracted HDF5 data."""

import h5py
from pathlib import Path

h5_file = Path("data/rosbag2_2026_01_14-14_51_24_ext/rosbag_data.h5")

print("="*80)
print("EXTRACTED DATA VERIFICATION")
print("="*80)

if h5_file.exists():
    with h5py.File(h5_file, 'r') as f:
        print(f"\nFile: {h5_file}")
        print(f"Size: {h5_file.stat().st_size / 1024:.1f} KB")
        print(f"\nGroups: {list(f.keys())}")
        
        if 'imu' in f:
            imu_count = f['imu']['timestamps'].shape[0]
            print(f"\n✅ IMU Data:")
            print(f"   - Messages: {imu_count}")
            print(f"   - Datasets: {list(f['imu'].keys())}")
            print(f"   - Expected: ~2,016 (201.6 Hz × 10s)")
            print(f"   - Status: {'PASS' if 1800 < imu_count < 2200 else 'FAIL'}")
            
        if 'gnss' in f:
            gnss_count = f['gnss']['timestamps'].shape[0]
            print(f"\n✅ GNSS Data:")
            print(f"   - Messages: {gnss_count}")
            print(f"   - Datasets: {list(f['gnss'].keys())}")
            print(f"   - Expected: ~100 (10 Hz × 10s)")
            print(f"   - Status: {'PASS' if 90 < gnss_count < 110 else 'FAIL'}")
        
        print(f"\nMetadata:")
        for key, val in f.attrs.items():
            print(f"   - {key}: {val}")
else:
    print(f"❌ File not found: {h5_file}")

print("="*80)
