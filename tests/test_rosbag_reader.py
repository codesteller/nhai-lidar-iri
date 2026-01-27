"""
Tests for ROSBag reader utility.
"""

import pytest
from pathlib import Path
from unittest.mock import Mock, MagicMock, patch
from nhai_lidar_iri.extraction.rosbag_reader import (
    ROSBagReader,
    BagInfo,
    TopicInfo,
    get_rosbag_info,
)


class TestTopicInfo:
    """Test TopicInfo dataclass."""
    
    def test_topic_info_creation(self):
        """Test creating a TopicInfo object."""
        topic = TopicInfo(
            name="/lidar_128/points",
            msg_type="sensor_msgs/msg/PointCloud2",
            msg_count=1000
        )
        assert topic.name == "/lidar_128/points"
        assert topic.msg_type == "sensor_msgs/msg/PointCloud2"
        assert topic.msg_count == 1000
        assert topic.serialization_format == "cdr"
    
    def test_topic_info_str(self):
        """Test TopicInfo string representation."""
        topic = TopicInfo(
            name="/camera1/image",
            msg_type="sensor_msgs/msg/Image",
            msg_count=500
        )
        str_repr = str(topic)
        assert "/camera1/image" in str_repr
        assert "sensor_msgs/msg/Image" in str_repr
        assert "500" in str_repr


class TestBagInfo:
    """Test BagInfo dataclass."""
    
    def test_bag_info_creation(self):
        """Test creating a BagInfo object."""
        topics = [
            TopicInfo("/topic1", "std_msgs/msg/String", 100),
            TopicInfo("/topic2", "sensor_msgs/msg/Image", 200),
        ]
        
        bag_info = BagInfo(
            path=Path("/path/to/bag"),
            duration_sec=10.5,
            start_time_ns=1000000000,
            end_time_ns=11500000000,
            topics=topics,
            message_count=300
        )
        
        assert bag_info.path == Path("/path/to/bag")
        assert bag_info.duration_sec == 10.5
        assert bag_info.message_count == 300
        assert len(bag_info.topics) == 2
    
    def test_bag_info_time_conversions(self):
        """Test nanosecond to second conversions."""
        bag_info = BagInfo(
            path=Path("/test"),
            duration_sec=5.0,
            start_time_ns=1000000000,  # 1 second
            end_time_ns=6000000000,    # 6 seconds
            topics=[],
            message_count=0
        )
        
        assert bag_info.start_time_sec == 1.0
        assert bag_info.end_time_sec == 6.0
    
    def test_bag_info_str(self):
        """Test BagInfo string representation."""
        topics = [TopicInfo("/test", "std_msgs/msg/String", 50)]
        bag_info = BagInfo(
            path=Path("/test/bag"),
            duration_sec=2.5,
            start_time_ns=0,
            end_time_ns=2500000000,
            topics=topics,
            message_count=50
        )
        
        str_repr = str(bag_info)
        assert "/test/bag" in str_repr
        assert "2.5" in str_repr or "2.50" in str_repr
        assert "50" in str_repr


class TestROSBagReader:
    """Test ROSBagReader class."""
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', False)
    def test_reader_import_error(self):
        """Test error when rosbag2_py is not available."""
        with pytest.raises(ImportError, match="rosbag2_py is not available"):
            ROSBagReader("/fake/path")
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', True)
    def test_reader_file_not_found(self):
        """Test error when bag path doesn't exist."""
        with pytest.raises(FileNotFoundError):
            ROSBagReader("/nonexistent/path")
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', True)
    @patch('nhai_lidar_iri.extraction.rosbag_reader.Path.exists')
    def test_reader_initialization(self, mock_exists):
        """Test successful reader initialization."""
        mock_exists.return_value = True
        reader = ROSBagReader("/fake/path")
        assert reader.bag_path == Path("/fake/path")
        assert reader._reader is None
        assert reader._bag_info is None
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', True)
    @patch('nhai_lidar_iri.extraction.rosbag_reader.Path.exists')
    @patch('nhai_lidar_iri.extraction.rosbag_reader.SequentialReader')
    def test_reader_open_close(self, mock_seq_reader, mock_exists):
        """Test opening and closing reader."""
        mock_exists.return_value = True
        mock_reader_instance = MagicMock()
        mock_seq_reader.return_value = mock_reader_instance
        
        reader = ROSBagReader("/fake/path")
        reader.open()
        
        assert mock_reader_instance.open.called
        
        reader.close()
        assert reader._reader is None
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', True)
    @patch('nhai_lidar_iri.extraction.rosbag_reader.Path.exists')
    @patch('nhai_lidar_iri.extraction.rosbag_reader.SequentialReader')
    def test_context_manager(self, mock_seq_reader, mock_exists):
        """Test using reader as context manager."""
        mock_exists.return_value = True
        mock_reader_instance = MagicMock()
        mock_seq_reader.return_value = mock_reader_instance
        
        with ROSBagReader("/fake/path") as reader:
            assert reader._reader is not None
        
        # Reader should be closed after context exit
        assert reader._reader is None
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', True)
    @patch('nhai_lidar_iri.extraction.rosbag_reader.Path.exists')
    @patch('nhai_lidar_iri.extraction.rosbag_reader.SequentialReader')
    def test_get_bag_info(self, mock_seq_reader, mock_exists):
        """Test extracting bag information."""
        mock_exists.return_value = True
        
        # Create mock metadata
        mock_topic_metadata = MagicMock()
        mock_topic_metadata.topic_metadata.name = "/test_topic"
        mock_topic_metadata.topic_metadata.type = "std_msgs/msg/String"
        mock_topic_metadata.topic_metadata.serialization_format = "cdr"
        mock_topic_metadata.message_count = 100
        
        mock_metadata = MagicMock()
        mock_metadata.topics_with_message_count = [mock_topic_metadata]
        mock_metadata.starting_time.nanoseconds = 1000000000
        mock_metadata.duration.nanoseconds = 5000000000
        mock_metadata.message_count = 100
        mock_metadata.storage_identifier = "mcap"
        
        mock_reader_instance = MagicMock()
        mock_reader_instance.get_metadata.return_value = mock_metadata
        mock_seq_reader.return_value = mock_reader_instance
        
        reader = ROSBagReader("/fake/path")
        bag_info = reader.get_bag_info()
        
        assert bag_info.message_count == 100
        assert bag_info.duration_sec == 5.0
        assert len(bag_info.topics) == 1
        assert bag_info.topics[0].name == "/test_topic"
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.HAS_ROSBAG2', True)
    @patch('nhai_lidar_iri.extraction.rosbag_reader.Path.exists')
    @patch('nhai_lidar_iri.extraction.rosbag_reader.SequentialReader')
    def test_get_sensor_topics(self, mock_seq_reader, mock_exists):
        """Test sensor topic categorization."""
        mock_exists.return_value = True
        
        # Create mock topics
        topics = [
            ("/lidar_128/points", "sensor_msgs/msg/PointCloud2", 100),
            ("/camera1/image", "sensor_msgs/msg/Image", 200),
            ("/camera1/camera_info", "sensor_msgs/msg/CameraInfo", 200),
            ("/imu/data", "sensor_msgs/msg/Imu", 500),
            ("/gnss/fix", "sensor_msgs/msg/NavSatFix", 100),
        ]
        
        mock_topics = []
        for name, msg_type, count in topics:
            mock_topic = MagicMock()
            mock_topic.topic_metadata.name = name
            mock_topic.topic_metadata.type = msg_type
            mock_topic.topic_metadata.serialization_format = "cdr"
            mock_topic.message_count = count
            mock_topics.append(mock_topic)
        
        mock_metadata = MagicMock()
        mock_metadata.topics_with_message_count = mock_topics
        mock_metadata.starting_time.nanoseconds = 0
        mock_metadata.duration.nanoseconds = 1000000000
        mock_metadata.message_count = 1100
        mock_metadata.storage_identifier = "mcap"
        
        mock_reader_instance = MagicMock()
        mock_reader_instance.get_metadata.return_value = mock_metadata
        mock_seq_reader.return_value = mock_reader_instance
        
        reader = ROSBagReader("/fake/path")
        sensors = reader.get_sensor_topics()
        
        assert len(sensors["lidar"]) == 1
        assert len(sensors["camera"]) == 1
        assert len(sensors["camera_info"]) == 1
        assert len(sensors["imu"]) == 1
        assert len(sensors["gnss"]) == 1


class TestConvenienceFunctions:
    """Test convenience functions."""
    
    @patch('nhai_lidar_iri.extraction.rosbag_reader.ROSBagReader')
    def test_get_rosbag_info(self, mock_reader_class):
        """Test get_rosbag_info convenience function."""
        mock_reader = MagicMock()
        mock_bag_info = MagicMock()
        mock_reader.get_bag_info.return_value = mock_bag_info
        mock_reader.__enter__.return_value = mock_reader
        mock_reader.__exit__.return_value = None
        mock_reader_class.return_value = mock_reader
        
        result = get_rosbag_info("/fake/path")
        
        assert result == mock_bag_info
        assert mock_reader.get_bag_info.called
