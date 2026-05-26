import sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores

def inspect_lidar(bag_path):
    print(f"Opening bag at {bag_path}...")
    typestore = get_typestore(Stores.LATEST)
    
    dtype = np.dtype([
        ('x', 'f4'),
        ('y', 'f4'),
        ('z', 'f4'),
        ('intensity', 'f4'),
        ('tag', 'u1'),
        ('line', 'u1'),
        ('timestamp', 'u8')
    ])
    
    with AnyReader([Path(bag_path)], default_typestore=typestore) as reader:
        connections = [conn for conn in reader.connections if conn.topic == "/livox/lidar"]
        if not connections:
            print("No /livox/lidar topic found!")
            return
            
        print("Reading the first few LiDAR messages...")
        count = 0
        for connection, timestamp, rawdata in reader.messages(connections=connections):
            msg = reader.deserialize(rawdata, connection.msgtype)
            
            # Convert raw bytes to numpy array
            pts = np.frombuffer(msg.data, dtype=dtype)
            
            print(f"\nScan #{count}:")
            print(f"  Header stamp: sec={msg.header.stamp.sec}, nanosec={msg.header.stamp.nanosec}")
            print(f"  Bag timestamp: {timestamp}")
            print(f"  Width: {msg.width}, Height: {msg.height}")
            print(f"  Total points: {len(pts)}")
            
            # Check for NaNs
            valid_mask = ~np.isnan(pts['x']) & ~np.isnan(pts['y']) & ~np.isnan(pts['z'])
            valid_count = np.sum(valid_mask)
            print(f"  Valid points (non-NaN): {valid_count} / {len(pts)} ({valid_count/len(pts)*100.0:.2f}%)")
            
            # Print coordinate range for valid points
            valid_pts = pts[valid_mask]
            if len(valid_pts) > 0:
                print(f"  X range: [{valid_pts['x'].min():.3f}, {valid_pts['x'].max():.3f}] m")
                print(f"  Y range: [{valid_pts['y'].min():.3f}, {valid_pts['y'].max():.3f}] m")
                print(f"  Z range: [{valid_pts['z'].min():.3f}, {valid_pts['z'].max():.3f}] m")
                print(f"  Intensity range: [{valid_pts['intensity'].min():.1f}, {valid_pts['intensity'].max():.1f}]")
                print(f"  Line range: [{valid_pts['line'].min()}, {valid_pts['line'].max()}]")
                print(f"  Tag range: [{valid_pts['tag'].min()}, {valid_pts['tag'].max()}]")
                
                # Check point-wise timestamps
                t_min = valid_pts['timestamp'].min()
                t_max = valid_pts['timestamp'].max()
                print(f"  Point-wise timestamps range: [{t_min}, {t_max}]")
                print(f"  Point-wise duration of scan: {(t_max - t_min) / 1e6:.2f} ms")
                print(f"  Difference between scan start and header stamp:")
                header_t_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                print(f"    Header stamp ns: {header_t_ns}")
                print(f"    Min point t ns:  {t_min}")
                print(f"    Diff (min t - header): {(t_min - header_t_ns) / 1e6:.2f} ms")
                print(f"    Diff (max t - header): {(t_max - header_t_ns) / 1e6:.2f} ms")
            
            count += 1
            if count >= 3:
                break

if __name__ == "__main__":
    bag_dir = "data/mrl_demo_slam_4"
    if len(sys.argv) > 1:
        bag_dir = sys.argv[1]
    inspect_lidar(bag_dir)
