import os
import sys
from pathlib import Path
import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores

def quaternion_to_rotation_matrix(q):
    # q is [x, y, z, w]
    x, y, z, w = q
    R = np.array([
        [1 - 2*y**2 - 2*z**2,     2*x*y - 2*z*w,       2*x*z + 2*y*w],
        [2*x*y + 2*z*w,           1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
        [2*x*z - 2*y*w,           2*y*z + 2*x*w,       1 - 2*x**2 - 2*y**2]
    ])
    return R

def test_projection(bag_path, num_scans=100, output_dir="outputs"):
    os.makedirs(output_dir, exist_ok=True)
    print(f"Opening bag at {bag_path}...")
    typestore = get_typestore(Stores.LATEST)
    
    # Load all odometry messages first for fast lookup
    odom_ts = []
    odom_poses = []
    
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
        print("Reading all odometry poses...")
        odom_conns = [conn for conn in reader.connections if conn.topic == "/m2_metal/hw/odom"]
        for conn, timestamp, rawdata in reader.messages(connections=odom_conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation
            
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            # If header timestamp is 0, use bag timestamp
            if t == 0:
                t = timestamp * 1e-9
                
            odom_ts.append(t)
            odom_poses.append((
                np.array([pos.x, pos.y, pos.z]),
                np.array([ori.x, ori.y, ori.z, ori.w])
            ))
            
        odom_ts = np.array(odom_ts)
        print(f"Loaded {len(odom_ts)} odometry poses.")
        
        # Now read LiDAR scans
        lidar_conns = [conn for conn in reader.connections if conn.topic == "/livox/lidar"]
        if not lidar_conns:
            print("No LiDAR topic found!")
            return
            
        all_points = []
        scan_count = 0
        
        print(f"Projecting first {num_scans} LiDAR scans...")
        for conn, timestamp, rawdata in reader.messages(connections=lidar_conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            
            # Scan timestamp
            t_lidar = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t_lidar == 0:
                t_lidar = timestamp * 1e-9
                
            # Find closest odom index
            idx = np.argmin(np.abs(odom_ts - t_lidar))
            odom_t = odom_ts[idx]
            dt = t_lidar - odom_t
            
            # Only use if we have a close match (e.g. within 0.1s)
            if np.abs(dt) > 0.1:
                continue
                
            pos, ori = odom_poses[idx]
            R = quaternion_to_rotation_matrix(ori)
            
            # Read points
            pts = np.frombuffer(msg.data, dtype=dtype)
            valid_mask = ~np.isnan(pts['x']) & ~np.isnan(pts['y']) & ~np.isnan(pts['z'])
            valid_pts = pts[valid_mask]
            
            if len(valid_pts) == 0:
                continue
                
            # Extract local coordinates
            xyz_local = np.vstack((valid_pts['x'], valid_pts['y'], valid_pts['z'])).T
            
            # Filter out points that are too close (e.g. self-collision with robot body)
            dist = np.linalg.norm(xyz_local, axis=1)
            valid_dist_mask = (dist > 0.5) & (dist < 40.0) # 0.5m to 40m range
            xyz_local = xyz_local[valid_dist_mask]
            
            # Transform to global frame: P_global = R * P_local + T
            xyz_global = xyz_local @ R.T + pos
            
            all_points.append(xyz_global)
            
            scan_count += 1
            if scan_count >= num_scans:
                break
                
    if not all_points:
        print("No points projected!")
        return
        
    combined_xyz = np.vstack(all_points)
    print(f"Projected {scan_count} scans. Total points: {len(combined_xyz)}")
    
    # Save as Open3D PointCloud
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(combined_xyz)
    
    # Voxel downsample to keep file size reasonable and remove redundancy
    pcd_down = pcd.voxel_down_sample(voxel_size=0.05) # 5cm voxel size
    print(f"Downsampled point cloud from {len(combined_xyz)} to {len(pcd_down.points)} points.")
    
    pcd_path = os.path.join(output_dir, "test_odom_projection.pcd")
    o3d.io.write_point_cloud(pcd_path, pcd_down)
    print(f"Saved point cloud to {pcd_path}")

if __name__ == "__main__":
    bag_dir = "data/mrl_demo_slam_4"
    if len(sys.argv) > 1:
        bag_dir = sys.argv[1]
    test_projection(bag_dir)
