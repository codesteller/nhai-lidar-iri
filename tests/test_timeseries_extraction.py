"""
Test time-series extraction functionality.

Tests for IMU and GNSS extraction to HDF5 format.
"""

import pytest
from pathlib import Path
import tempfile
import sys

# Test configuration
ROSBAG_PATH = "NHAI_rosbags/rosbag2_2026_01_14-14_51_24"
IMU_TOPIC = "/imu/data"
GNSS_TOPIC = "/gnss/fix"


def test_timeseries_extractor_imports():
    """Test that time-series extractor modules can be imported."""
    from nhai_lidar_iri.extraction.timeseries_extractor import (
        IMUExtractor,
        GNSSExtractor,
        extract_timeseries_data,
        HAS_HDF5,
    )
    assert HAS_HDF5, "h5py is required for this test"


def test_imu_extractor_initialization():
    """Test IMU extractor initialization."""
    from nhai_lidar_iri.extraction.timeseries_extractor import IMUExtractor
    
    rosbag_path = Path(ROSBAG_PATH)
    if not rosbag_path.exists():
        pytest.skip(f"Test rosbag not found: {rosbag_path}")
    
    extractor = IMUExtractor(str(rosbag_path), IMU_TOPIC)
    assert extractor.bag_path == rosbag_path
    assert extractor.topic == IMU_TOPIC


def test_gnss_extractor_initialization():
    """Test GNSS extractor initialization."""
    from nhai_lidar_iri.extraction.timeseries_extractor import GNSSExtractor
    
    rosbag_path = Path(ROSBAG_PATH)
    if not rosbag_path.exists():
        pytest.skip(f"Test rosbag not found: {rosbag_path}")
    
    extractor = GNSSExtractor(str(rosbag_path), GNSS_TOPIC)
    assert extractor.bag_path == rosbag_path
    assert extractor.topic == GNSS_TOPIC


def test_imu_extraction_to_hdf5():
    """Test IMU extraction to HDF5 file."""
    from nhai_lidar_iri.extraction.timeseries_extractor import IMUExtractor
    import h5py
    
    rosbag_path = Path(ROSBAG_PATH)
    if not rosbag_path.exists():
        pytest.skip(f"Test rosbag not found: {rosbag_path}")
    
    with tempfile.NamedTemporaryFile(suffix='.h5', delete=False) as tmp:
        tmp_path = Path(tmp.name)
    
    try:
        extractor = IMUExtractor(str(rosbag_path), IMU_TOPIC)
        
        with h5py.File(tmp_path, 'w') as f:
            imu_group = f.create_group('imu')
            stats = extractor.extract_to_hdf5(imu_group)
        
        # Check that file was created
        assert tmp_path.exists()
        
        # Check statistics
        assert 'count' in stats
        assert stats['count'] > 0
        assert 'duration_sec' in stats
        assert 'rate_hz' in stats
        
        # Verify HDF5 structure
        with h5py.File(tmp_path, 'r') as f:
            assert 'imu' in f
            imu_group = f['imu']
            
            # Check datasets
            assert 'timestamps' in imu_group
            assert 'orientation' in imu_group
            assert 'angular_velocity' in imu_group
            assert 'linear_acceleration' in imu_group
            
            # Check shapes
            n = len(imu_group['timestamps'])
            assert n == stats['count']
            assert imu_group['orientation'].shape == (n, 4)
            assert imu_group['angular_velocity'].shape == (n, 3)
            assert imu_group['linear_acceleration'].shape == (n, 3)
            
            # Check metadata
            assert 'topic' in imu_group.attrs
            assert 'message_type' in imu_group.attrs
            assert 'count' in imu_group.attrs
            assert 'duration_sec' in imu_group.attrs
            assert 'rate_hz' in imu_group.attrs
    
    finally:
        # Clean up
        if tmp_path.exists():
            tmp_path.unlink()


def test_gnss_extraction_to_hdf5():
    """Test GNSS extraction to HDF5 file."""
    from nhai_lidar_iri.extraction.timeseries_extractor import GNSSExtractor
    import h5py
    
    rosbag_path = Path(ROSBAG_PATH)
    if not rosbag_path.exists():
        pytest.skip(f"Test rosbag not found: {rosbag_path}")
    
    with tempfile.NamedTemporaryFile(suffix='.h5', delete=False) as tmp:
        tmp_path = Path(tmp.name)
    
    try:
        extractor = GNSSExtractor(str(rosbag_path), GNSS_TOPIC)
        
        with h5py.File(tmp_path, 'w') as f:
            gnss_group = f.create_group('gnss')
            stats = extractor.extract_to_hdf5(gnss_group)
        
        # Check that file was created
        assert tmp_path.exists()
        
        # Check statistics
        assert 'count' in stats
        assert stats['count'] > 0
        assert 'duration_sec' in stats
        assert 'rate_hz' in stats
        
        # Verify HDF5 structure
        with h5py.File(tmp_path, 'r') as f:
            assert 'gnss' in f
            gnss_group = f['gnss']
            
            # Check datasets
            assert 'timestamps' in gnss_group
            assert 'latitude' in gnss_group
            assert 'longitude' in gnss_group
            assert 'altitude' in gnss_group
            assert 'position_covariance' in gnss_group
            assert 'status' in gnss_group
            
            # Check shapes
            n = len(gnss_group['timestamps'])
            assert n == stats['count']
            assert gnss_group['latitude'].shape == (n,)
            assert gnss_group['longitude'].shape == (n,)
            assert gnss_group['altitude'].shape == (n,)
            assert gnss_group['position_covariance'].shape == (n, 9)
            assert gnss_group['status'].shape == (n,)
            
            # Check metadata
            assert 'topic' in gnss_group.attrs
            assert 'message_type' in gnss_group.attrs
            assert 'count' in gnss_group.attrs
            assert 'duration_sec' in gnss_group.attrs
            assert 'rate_hz' in gnss_group.attrs
    
    finally:
        # Clean up
        if tmp_path.exists():
            tmp_path.unlink()


def test_extract_all_timeseries():
    """Test extraction of all time-series data (IMU + GNSS)."""
    from nhai_lidar_iri.extraction.timeseries_extractor import extract_timeseries_data
    import h5py
    
    rosbag_path = Path(ROSBAG_PATH)
    if not rosbag_path.exists():
        pytest.skip(f"Test rosbag not found: {rosbag_path}")
    
    with tempfile.NamedTemporaryFile(suffix='.h5', delete=False) as tmp:
        tmp_path = Path(tmp.name)
    
    try:
        # Extract all data
        stats = extract_timeseries_data(
            bag_path=str(rosbag_path),
            output_path=tmp_path,
            imu_topic=IMU_TOPIC,
            gnss_topic=GNSS_TOPIC,
            extract_imu=True,
            extract_gnss=True,
        )
        
        # Check that file was created
        assert tmp_path.exists()
        
        # Check statistics
        assert 'imu' in stats
        assert 'gnss' in stats
        assert stats['imu']['count'] > 0
        assert stats['gnss']['count'] > 0
        
        # Verify HDF5 structure
        with h5py.File(tmp_path, 'r') as f:
            # Check global attributes
            assert 'bag_path' in f.attrs
            assert 'rosbag_name' in f.attrs
            
            # Check groups
            assert 'imu' in f
            assert 'gnss' in f
            assert 'sync_indices' in f
            assert 'metadata' in f
            
            # Check metadata group
            metadata = f['metadata']
            assert 'extraction_version' in metadata.attrs
    
    finally:
        # Clean up
        if tmp_path.exists():
            tmp_path.unlink()


def test_extract_imu_only():
    """Test extraction of IMU data only."""
    from nhai_lidar_iri.extraction.timeseries_extractor import extract_timeseries_data
    import h5py
    
    rosbag_path = Path(ROSBAG_PATH)
    if not rosbag_path.exists():
        pytest.skip(f"Test rosbag not found: {rosbag_path}")
    
    with tempfile.NamedTemporaryFile(suffix='.h5', delete=False) as tmp:
        tmp_path = Path(tmp.name)
    
    try:
        # Extract IMU only
        stats = extract_timeseries_data(
            bag_path=str(rosbag_path),
            output_path=tmp_path,
            imu_topic=IMU_TOPIC,
            gnss_topic=GNSS_TOPIC,
            extract_imu=True,
            extract_gnss=False,
        )
        
        # Check statistics
        assert 'imu' in stats
        assert 'gnss' not in stats
        
        # Verify HDF5 structure
        with h5py.File(tmp_path, 'r') as f:
            assert 'imu' in f
            assert 'gnss' not in f
    
    finally:
        # Clean up
        if tmp_path.exists():
            tmp_path.unlink()


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
