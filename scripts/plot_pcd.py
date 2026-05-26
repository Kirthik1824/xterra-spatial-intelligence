import os
import sys
import numpy as np
import open3d as o3d
import matplotlib.pyplot as plt

def plot_pcd(pcd_path, output_dir="outputs", max_points=150000):
    os.makedirs(output_dir, exist_ok=True)
    print(f"Loading point cloud from {pcd_path}...")
    pcd = o3d.io.read_point_cloud(pcd_path)
    points = np.asarray(pcd.points)
    
    if len(points) == 0:
        print("Point cloud is empty!")
        return
        
    print(f"Loaded {len(points)} points.")
    
    # If the point cloud is too large, downsample for plotting
    if len(points) > max_points:
        print(f"Downsampling for plotting from {len(points)} to {max_points} points...")
        # Voxel downsample first to maintain spatial distribution
        voxel_size = 0.15 # 15cm
        pcd_down = pcd.voxel_down_sample(voxel_size=voxel_size)
        points_down = np.asarray(pcd_down.points)
        print(f"Voxel downsampled to {len(points_down)} points.")
        
        # If still too large, take random sample
        if len(points_down) > max_points:
            idx = np.random.choice(len(points_down), max_points, replace=False)
            points = points_down[idx]
        else:
            points = points_down
    
    print(f"Plotting {len(points)} points...")
    xs = points[:, 0]
    ys = points[:, 1]
    zs = points[:, 2]
    
    # 1. Top-down view (X vs Y)
    plt.figure(figsize=(12, 10))
    # Color by Z height to show floor vs walls/ceiling
    sc = plt.scatter(xs, ys, s=0.5, c=zs, cmap='viridis', alpha=0.6)
    plt.colorbar(sc, label='Z (Height in meters)')
    plt.title(f"Bird's Eye View of Point Cloud ({pcd_path})")
    plt.xlabel("X (meters)")
    plt.ylabel("Y (meters)")
    plt.grid(True)
    plt.axis('equal')
    
    top_down_path = os.path.join(output_dir, "pcd_top_down.png")
    plt.savefig(top_down_path, dpi=300, bbox_inches='tight')
    print(f"Top-down plot saved to {top_down_path}")
    
    # 2. Side view (Y vs Z)
    plt.figure(figsize=(12, 6))
    plt.scatter(ys, zs, s=0.5, c='blue', alpha=0.3)
    plt.title("Side View (Y vs Z)")
    plt.xlabel("Y (meters)")
    plt.ylabel("Z (meters)")
    plt.grid(True)
    plt.axis('equal')
    
    side_view_path = os.path.join(output_dir, "pcd_side_view.png")
    plt.savefig(side_view_path, dpi=300, bbox_inches='tight')
    print(f"Side view plot saved to {side_view_path}")

if __name__ == "__main__":
    pcd_file = "outputs/full_map.pcd"
    if len(sys.argv) > 1:
        pcd_file = sys.argv[1]
    plot_pcd(pcd_file)
