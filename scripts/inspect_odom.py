import os
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores

def inspect_odom(bag_path, output_dir="outputs"):
    os.makedirs(output_dir, exist_ok=True)
    print(f"Opening bag at {bag_path}...")
    
    typestore = get_typestore(Stores.LATEST)
    
    xs, ys, zs = [], [], []
    ts = []
    
    with AnyReader([Path(bag_path)], default_typestore=typestore) as reader:
        # Filter for odom topic
        connections = [conn for conn in reader.connections if conn.topic == "/m2_metal/hw/odom"]
        if not connections:
            print("No /m2_metal/hw/odom topic found!")
            return
            
        print("Reading odometry messages...")
        count = 0
        for connection, timestamp, rawdata in reader.messages(connections=connections):
            msg = reader.deserialize(rawdata, connection.msgtype)
            pos = msg.pose.pose.position
            xs.append(pos.x)
            ys.append(pos.y)
            zs.append(pos.z)
            ts.append(timestamp / 1e9) # Convert to seconds
            count += 1
            if count % 50000 == 0:
                print(f"  Processed {count} messages...")
                
    xs = np.array(xs)
    ys = np.array(ys)
    zs = np.array(zs)
    ts = np.array(ts)
    
    duration = ts[-1] - ts[0]
    print(f"\nOdometry Summary:")
    print(f"  Total messages: {len(xs)}")
    print(f"  Duration: {duration:.2f} seconds ({duration/60.0:.2f} minutes)")
    print(f"  X range: [{xs.min():.3f}, {xs.max():.3f}] | Delta: {xs.max() - xs.min():.3f} m")
    print(f"  Y range: [{ys.min():.3f}, {ys.max():.3f}] | Delta: {ys.max() - ys.min():.3f} m")
    print(f"  Z range: [{zs.min():.3f}, {zs.max():.3f}] | Delta: {zs.max() - zs.min():.3f} m")
    
    # Plot trajectory
    plt.figure(figsize=(10, 8))
    plt.plot(xs, ys, 'b-', label='Odometry Trajectory')
    plt.scatter(xs[0], ys[0], color='green', marker='o', s=100, label='Start')
    plt.scatter(xs[-1], ys[-1], color='red', marker='x', s=100, label='End')
    plt.title("Robot Odometry Trajectory (Odom Frame)")
    plt.xlabel("X (meters)")
    plt.ylabel("Y (meters)")
    plt.grid(True)
    plt.legend()
    plt.axis('equal')
    
    traj_path = os.path.join(output_dir, "odom_trajectory.png")
    plt.savefig(traj_path, dpi=300)
    print(f"Trajectory plot saved to {traj_path}")
    
    # Plot Z over time
    plt.figure(figsize=(10, 4))
    plt.plot(ts - ts[0], zs, 'r-')
    plt.title("Robot Z height over time")
    plt.xlabel("Time (seconds)")
    plt.ylabel("Z (meters)")
    plt.grid(True)
    
    z_path = os.path.join(output_dir, "odom_z.png")
    plt.savefig(z_path, dpi=300)
    print(f"Z plot saved to {z_path}")

if __name__ == "__main__":
    bag_dir = "data/mrl_demo_slam_4"
    if len(sys.argv) > 1:
        bag_dir = sys.argv[1]
    inspect_odom(bag_dir)
