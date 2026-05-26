# xTerra Robotics — Spatial Intelligence Assignment

> **Candidate:** Kirthik M  
> **Assignment:** Spatial Intelligence Layer from Raw Sensor Data  
> **Dataset:** `mrl_demo_slam_4` — 12.8 min ROS 2 bag, Livox Mid-360 LiDAR + IMU + RGB Camera  
> **Environment:** `conda activate xterra` (Python 3.10)

---

## What This Project Does

This project builds a **complete spatial intelligence layer** from raw ROS 2 bag data recorded on xTerra Robotics platforms. Given only sensor streams (LiDAR + IMU + Camera), it produces:

| Output | File | Description |
|---|---|---|
| 3D Point Cloud Map | `outputs/full_map.pcd` | Globally consistent 3D reconstruction |
| 2D Occupancy Grid | `outputs/occupancy_grid.pgm` + `.yaml` | Navigation-ready floor plan |
| Ground Segmentation | `outputs/ground.pcd` + `outputs/obstacles.pcd` | Traversable vs. non-traversable separation |
| Semantic Map | `outputs/semantic_map.json` | Object labels with positions |
| Spatial Memory DB | `outputs/spatial_memory.sqlite` | Queryable environment database |

---

## Dataset

**File:** `mrl_demo_slam_4` (ROS 2 bag, SQLite3 format)  
**Duration:** 769 seconds (~12.8 minutes)  
**Environment size:** ~16m × 34m, flat terrain (Z variation < 5cm)

| Topic | Type | Hz | Description |
|---|---|---|---|
| `/livox/lidar` | `PointCloud2` | 10 Hz | Livox Mid-360 LiDAR — ~20,000 pts/scan |
| `/livox/imu` | `Imu` | 200 Hz | Built-in IMU (angular velocity + linear acceleration) |
| `/m2_metal/hw/odom` | `Odometry` | 427 Hz | Hardware wheel odometry |
| `/arm_cam/rgb/compressed` | `CompressedImage` | 15 Hz | RGB camera on robot arm |
| `/arm_cam/elevation_mapping/points` | `PointCloud2` | 15 Hz | Depth camera point cloud |

**Sensor:** Livox Mid-360 — solid-state LiDAR with 360° horizontal, ~59° vertical FOV. 4-beam non-repetitive scan pattern. Per-point timestamps in nanoseconds.

---

## Architecture

```
Layer 0 — Raw Input
  ROS 2 bag (.db3 + metadata.yaml)

Layer 1 — Data Ingestion & Preprocessing
  rosbags (Python) → deserialize CDR messages
  Timestamp synchronization (odom @ 427Hz ↔ LiDAR @ 10Hz)
  Point filtering (range, NaN, tag)

Layer 2 — SLAM / Pose-Driven Map Building
  Odometry projection (odom poses → transform each scan to global frame)
  [Future: ICP refinement, FAST-LIO2]
  Output: globally accumulated 3D point cloud

Layer 3 — 3D Point Cloud Map Output
  Voxel downsampling (5cm) — removes redundancy
  Saved as .pcd (Open3D format)

Layer 4a — Ground Segmentation (Patchwork++ / RANSAC)
  Separate floor points from obstacle points

Layer 4b — Semantic Labeling
  DBSCAN clustering + geometric heuristics
  YOLOv8 on camera frames for visual labels

Layer 5a — 2D Occupancy Grid
  Project obstacle cloud → nav_msgs/OccupancyGrid format
  .pgm + .yaml output

Layer 5b — Spatial Memory Store
  SQLite + JSON — queryable object database

Layer 6 — Output & Visualization
  Matplotlib (2D maps), Open3D (3D renders)
  Architecture doc, failure analysis, scalability roadmap
```

---

## Setup

### Prerequisites
- Miniconda or Anaconda
- ~20GB free disk space (for dataset + outputs)

### Environment
```bash
conda create -n xterra python=3.10
conda activate xterra
pip install rosbags open3d numpy matplotlib scipy pyyaml
```

### Dataset
Place the extracted bag folder at:
```
data/mrl_demo_slam_4/
  mrl_demo_slam_4_0.db3
  metadata.yaml
```

---

## Running the Pipeline

### Step 1: Inspect the Bag
```bash
conda activate xterra
python scripts/inspect_bag.py
```
Prints all topics, message types, and a sample message from each.

### Step 2: Analyze Odometry (Trajectory)
```bash
python scripts/inspect_odom.py
# Output: outputs/odom_trajectory.png, outputs/odom_z.png
```

### Step 3: Inspect LiDAR Format
```bash
python scripts/inspect_lidar.py
# Prints field layout, point counts, timestamp analysis
```

### Step 4: Build Full 3D Map
```bash
python scripts/build_full_map.py
# Output: outputs/full_map.pcd (~7.87M points, 121MB)
```

### Step 5: Visualize Point Cloud
```bash
python scripts/plot_pcd.py outputs/full_map.pcd
# Output: outputs/pcd_top_down.png, outputs/pcd_side_view.png
```

---

## Repository Structure

```
xTerra Robotics/
├── data/                          # Raw bag data (git-ignored, too large)
│   └── mrl_demo_slam_4/
│       ├── mrl_demo_slam_4_0.db3
│       └── metadata.yaml
├── scripts/                       # All processing scripts
│   ├── inspect_bag.py             # Dataset inspection
│   ├── inspect_odom.py            # Odometry trajectory analysis
│   ├── inspect_lidar.py           # LiDAR format analysis
│   ├── test_projection.py         # Proof-of-concept (100 scans)
│   ├── build_full_map.py          # Full 3D map builder
│   └── plot_pcd.py                # Point cloud visualization
├── outputs/                       # Generated outputs
│   ├── odom_trajectory.png        # Robot path visualization
│   ├── odom_z.png                 # Robot height over time
│   ├── pcd_top_down.png           # Bird's-eye view of full map
│   ├── pcd_side_view.png          # Side view of full map
│   └── full_map.pcd               # Full 3D map (git-ignored, 121MB)
├── docs/                          # Documentation
│   └── PROGRESS.md                # Detailed progress log
├── config/                        # Configuration files
├── README.md                      # This file
└── .gitignore
```

---

## Progress

See [`docs/PROGRESS.md`](docs/PROGRESS.md) for detailed stage-by-stage progress log.

**Current status:** Stage 2 complete (3D map built). Next: ICP refinement + Ground Segmentation.

---

## Key Design Decisions

| Decision | Rationale |
|---|---|
| `rosbags` over full ROS install | Pure Python, no system dependencies, works anywhere |
| Nearest-neighbor timestamp sync | Odom at 427Hz is 43× faster than LiDAR; match is always <2ms |
| Two-stage voxel downsampling | Local (per-scan) reduces transform load; global merges overlaps |
| `step=3` scan sampling | Consecutive scans 100ms apart → 300ms still captures all geometry |
| Bag timestamps for odom | Odom header stamps are zero — driver bug, use bag record time instead |

---

## Failure Analysis (Preliminary)

- **Odometry drift:** Visible as map smearing and circular arc artifacts. Pure odom projection is insufficient for a clean map. Solution: ICP refinement or FAST-LIO2.
- **No extrinsic calibration:** Camera-LiDAR transform unknown → cannot directly fuse color onto 3D points. Workaround: spatial proximity association.
- **Livox hardware clock:** Per-point timestamps use a different clock epoch than Unix time → cannot use for absolute time sync. Using header stamps instead.
- **Single session:** Map covers one recording. Multi-session fusion not yet implemented.

---

## Future Scalability Roadmap

- **FAST-LIO2 integration:** Replace odom projection with full IMU-LiDAR tight coupling for drift-free maps
- **Loop closure:** ScanContext descriptor-based place recognition + GTSAM pose graph optimization
- **Multi-session fusion:** Align multiple bag files using global descriptors
- **Dynamic obstacle filtering:** Temporal consistency check to remove moving objects
- **NeRF / Gaussian Splatting:** Neural scene representation for photorealistic rendering
- **LLM spatial querying:** Natural language interface to the spatial memory database
