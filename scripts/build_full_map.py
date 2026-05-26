import os
import sys
from pathlib import Path
import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores

def quaternion_to_rotation_matrix(q):
    x, y, z, w = q
    R = np.array([
        [1 - 2*y**2 - 2*z**2,     2*x*y - 2*z*w,       2*x*z + 2*y*w],
        [2*x*y + 2*z*w,           1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
        [2*x*z - 2*y*w,           2*y*z + 2*x*w,       1 - 2*x**2 - 2*y**2]
    ])
    return R

def build_full_map(bag_path, step=3, voxel_size=0.05, output_dir="outputs"):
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
        all_intensities = []
        scan_index = 0
        projected_count = 0
        
        print(f"Projecting every {step}-th LiDAR scan with voxel_size={voxel_size}...")
        for conn, timestamp, rawdata in reader.messages(connections=lidar_conns):
            scan_index += 1
            if scan_index % step != 0:
                continue
                
            msg = reader.deserialize(rawdata, conn.msgtype)
            
            # Scan timestamp
            t_lidar = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t_lidar == 0:
                t_lidar = timestamp * 1e-9
                
            # Find closest odom index
            idx = np.argmin(np.abs(odom_ts - t_lidar))
            odom_t = odom_ts[idx]
            dt = t_lidar - odom_t
            
            # Only use if we have a close match (within 0.1s)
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
                
            # Extract local coordinates and intensities
            xyz_local = np.vstack((valid_pts['x'], valid_pts['y'], valid_pts['z'])).T
            intensities_local = valid_pts['intensity']
            
            # Filter out points that are too close or too far
            dist = np.linalg.norm(xyz_local, axis=1)
            valid_dist_mask = (dist > 0.5) & (dist < 40.0)
            xyz_local = xyz_local[valid_dist_mask]
            intensities_local = intensities_local[valid_dist_mask]
            
            if len(xyz_local) == 0:
                continue
                
            # Downsample locally to save memory and CPU
            pcd_temp = o3d.geometry.PointCloud()
            pcd_temp.points = o3d.utility.Vector3dVector(xyz_local)
            # Store intensity as colors (since Open3D doesn't have a direct intensity field on PointCloud,
            # we can put it in colors as [i, i, i] normalized or raw)
            colors_temp = np.vstack((intensities_local, intensities_local, intensities_local)).T / 255.0
            pcd_temp.colors = o3d.utility.Vector3dVector(colors_temp)
            
            pcd_down = pcd_temp.voxel_down_sample(voxel_size=voxel_size)
            
            xyz_down = np.asarray(pcd_down.points)
            colors_down = np.asarray(pcd_down.colors)
            
            # Transform to global frame
            xyz_global = xyz_down @ R.T + pos
            
            all_points.append(xyz_global)
            all_intensities.append(colors_down[:, 0] * 255.0) # retrieve intensity
            
            projected_count += 1
            if projected_count % 200 == 0:
                print(f"  Projected {projected_count} scans...")
                
    if not all_points:
        print("No points projected!")
        return
        
    combined_xyz = np.vstack(all_points)
    combined_intensities = np.concatenate(all_intensities)
    print(f"Finished projecting. Total points before global downsampling: {len(combined_xyz)}")
    
    # Final global voxel downsampling
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(combined_xyz)
    colors = np.vstack((combined_intensities, combined_intensities, combined_intensities)).T / 255.0
    pcd.colors = o3d.utility.Vector3dVector(colors)
    
    print("Performing global voxel downsampling...")
    pcd_down = pcd.voxel_down_sample(voxel_size=voxel_size)
    print(f"Global downsampling complete. Points: {len(pcd_down.points)}")
    
    pcd_path = os.path.join(output_dir, "full_map.pcd")
    o3d.io.write_point_cloud(pcd_path, pcd_down)
    print(f"Saved full map to {pcd_path}")

if __name__ == "__main__":
    bag_dir = "data/mrl_demo_slam_4"
    if len(sys.argv) > 1:
        bag_dir = sys.argv[1]
    
    # We will build the full map by projecting every 3rd scan
    build_full_map(bag_dir, step=3, voxel_size=0.05)
