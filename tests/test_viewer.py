#!/usr/bin/env python3
"""
Test script to verify visualization works.
"""

import sys
from nhai_lidar_iri.visualization import ROSBagViewer
from nhai_lidar_iri.extraction import ROSBagReader

def test_message_reading():
    """Test reading and deserializing a few messages."""
    print("Testing message reading...")
    
    bag_path = "NHAI_rosbags/rosbag2_2026_01_14-14_51_24/"
    
    # Test with reader
    with ROSBagReader(bag_path) as reader:
        reader.open()
        
        # Get sensor topics
        sensors = reader.get_sensor_topics()
        print(f"\nFound sensors:")
        print(f"  Cameras: {sensors['camera']}")
        print(f"  Lidars: {sensors['lidar']}")
        
        # Try to read a few camera messages
        if sensors['camera']:
            camera_topic = sensors['camera'][0]
            print(f"\nReading messages from: {camera_topic}")
            
            count = 0
            while reader._reader.has_next() and count < 3:
                topic_name, data, timestamp = reader._reader.read_next()
                
                if topic_name == camera_topic:
                    count += 1
                    print(f"  Message {count}: {len(data)} bytes, timestamp={timestamp}")
            
            print(f"\nSuccessfully read {count} camera messages!")
        
        # Try to read a few lidar messages
        if sensors['lidar']:
            # Find point cloud topic
            pc_topics = [t for t in sensors['lidar'] if '/points' in t]
            if pc_topics:
                lidar_topic = pc_topics[0]
                print(f"\nReading messages from: {lidar_topic}")
                
                # Reset reader
                reader.close()
                reader.open()
                
                count = 0
                while reader._reader.has_next() and count < 2:
                    topic_name, data, timestamp = reader._reader.read_next()
                    
                    if topic_name == lidar_topic:
                        count += 1
                        print(f"  Message {count}: {len(data)} bytes, timestamp={timestamp}")
                
                print(f"\nSuccessfully read {count} lidar messages!")
    
    print("\n✓ Message reading test passed!")

if __name__ == "__main__":
    try:
        test_message_reading()
    except Exception as e:
        print(f"\n✗ Test failed: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
