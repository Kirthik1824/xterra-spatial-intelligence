# Progress Log — xTerra Robotics Spatial Intelligence Assignment

> This file is updated after every major stage of the pipeline.  
> Format: Date | Stage | What was done | Key findings | What's next

---

## Stage 0 — Assignment Analysis & Planning
**Date:** 2026-05-26  
**Status:** ✅ Complete

### What Was Done
- Read and analyzed the full assignment problem statement.
- Researched current best-in-class methods for each deliverable.
- Created a full architecture diagram and day-by-day execution plan.

### Plan Overview

| Deliverable | Chosen Approach | Rationale |
|---|---|---|
| 3D Point Cloud Map | Odometry projection + ICP refinement | No ROS install needed; odom at 427Hz provides good initial trajectory |
| SLAM / Loop Closure | FAST-LIO2 (future) | Best accuracy on Livox sensors; IMU-tight-coupled |
| Ground Segmentation | RANSAC plane fitting → Patchwork++ | RANSAC is pure Python; flat terrain makes it accurate |
| 2D Occupancy Grid | Obstacle cloud → NumPy grid projection | Standard nav_msgs format output |
| Semantic Mapping | DBSCAN clusters + YOLOv8 on camera images | Camera data discovered in bag |
| Spatial Memory | SQLite + JSON with CLI query interface | Lightweight, queryable, portable |

### Architecture (4-Layer Separation)
```
Layer 1: Ingestion     → rosbags (pure Python, no ROS needed)
Layer 2: SLAM          → odom + ICP → poses + 3D map
Layer 3: Representation→ ground, obstacles, 2D grid, semantic labels
Layer 4: Intelligence  → spatial memory DB, query API
```

### Key Decisions Made
- **No full ROS install** — `rosbags` library handles bag reading natively.
- **Separate `xterra` conda env** — clean, isolated, reproducible.
- **Step-by-step validation** — test on 100 scans before running full pipeline.

---

## Stage 1 — Environment Setup
**Date:** 2026-05-26  
**Status:** ✅ Complete

### What Was Done
- Created conda environment `xterra` (Python 3.10).
- Installed: `rosbags`, `open3d`, `numpy`, `matplotlib`, `scipy`, `pyyaml`.
- Verified all imports work correctly.

### Command
```bash
conda create -n xterra python=3.10
conda activate xterra
pip install rosbags open3d numpy matplotlib scipy pyyaml
```

### Outcome
All packages installed successfully. `rosbags==0.11.2`, `open3d==0.19.0`.

### Notes
- `rosbags` uses `Stores.LATEST` typestore to deserialize ROS 2 messages without a ROS install.
- `SIH` env (538MB) kept — small, does not interfere.

---

## Stage 2 — Dataset Inspection & Analysis
**Date:** 2026-05-26  
**Status:** ✅ Complete

### What Was Done
- Extracted `mrl_demo_slam_4.zip` (4.3GB) → `data/mrl_demo_slam_4/` (~12GB uncompressed).
- Ran `scripts/inspect_bag.py` — discovered all 5 sensor streams.
- Ran `scripts/inspect_odom.py` — analyzed robot trajectory and movement.
- Ran `scripts/inspect_lidar.py` — analyzed LiDAR format and fields.

### Key Findings

#### Sensor: Livox Mid-360 (NOT a spinning LiDAR)
- Solid-state, non-repetitive rosette scan pattern
- 4 laser lines (field: `line` 0–3)
- ~20,000 points per scan at 10 Hz
- Per-point `timestamp` field in Livox hardware clock (NOT Unix epoch)
- All points valid (100% non-NaN) — very clean sensor

#### Topics Discovered
| Topic | Hz | Messages | Notes |
|---|---|---|---|
| `/livox/lidar` | 10 | 7,429 | Livox Mid-360, 20k pts/scan |
| `/livox/imu` | 200 | 148,226 | Built-in IMU, no orientation estimate |
| `/m2_metal/hw/odom` | 427 | 328,774 | Wheel odometry, **header stamps = 0** (bug) |
| `/arm_cam/rgb/compressed` | 15 | 11,170 | JPEG RGB camera — **unexpected bonus** |
| `/arm_cam/elevation_mapping/points` | 15 | 11,200 | Depth camera cloud w/ RGB |

#### Environment Statistics
| Property | Value |
|---|---|
| Recording Duration | 769 seconds (~12.8 minutes) |
| X Travel Range | 16.02 meters |
| Y Travel Range | 33.82 meters |
| Z Variation | 0.043 meters (flat!) |
| Terrain Type | Indoor/structured, essentially flat |

#### Important Quirks
1. **Odom header stamps are zero** → must use bag record timestamp instead
2. **Livox per-point timestamps** use a different clock epoch → cannot use for absolute sync; use header stamp
3. **Camera extrinsic calibration unknown** → cannot directly fuse camera pixels onto 3D points

### Outputs Generated
- `outputs/odom_trajectory.png` — robot path bird's-eye view
- `outputs/odom_z.png` — robot Z height over time

### Plan Update After Findings
- Original plan assumed no camera → **upgrade**: use YOLOv8 on camera images for semantic labels
- Camera-LiDAR fusion requires extrinsic calibration → workaround: spatial proximity association
- Odom drift clearly visible → ICP refinement is necessary before ground/semantic stages

---

## Stage 3 — Odometry-Projection Map (Baseline)
**Date:** 2026-05-26  
**Status:** ✅ Complete

### What Was Done

#### Step 3a: Proof of Concept (100 scans) — `test_projection.py`
- Loaded all 328,774 odom poses into memory as NumPy arrays
- For each LiDAR scan: matched header timestamp to nearest odom pose via `argmin(|odom_ts - t_lidar|)`
- Converted quaternion to 3×3 rotation matrix
- Filtered points by range (0.5m – 40.0m)
- Applied transform: `P_global = R @ P_local + t`
- Downsampled with 5cm voxel grid
- **Result:** 96,637 points from first 100 scans → `outputs/test_odom_projection.pcd`

#### Step 3b: Full Map Build — `build_full_map.py`
- Projected every 3rd LiDAR scan (step=3 → 2,477 scans)
- Two-stage voxel downsampling: per-scan (5cm) + global (5cm)
- **Result:** 7,866,212 points → `outputs/full_map.pcd` (121MB)

### Core Math
```
P_global = R_odom · P_local + T_odom
```
Where `R_odom` is the 3×3 rotation matrix derived from the odom quaternion, and `T_odom` is the robot's position vector.

### Observations
- **100-scan map:** Sharp edges, clear wall geometry (robot barely moved)
- **Full map:** "Filled" center (ground seen from all traversed positions) + arc artifacts (Livox scan pattern) + smearing (odom drift)
- This is **expected behavior** — confirms that raw odom projection reveals drift, justifying ICP refinement

### Outputs Generated
- `outputs/test_odom_projection.pcd` — 100-scan proof of concept
- `outputs/full_map.pcd` — complete 7.87M point odom-projection map
- `outputs/pcd_top_down.png` — bird's-eye view of full map
- `outputs/pcd_side_view.png` — side profile of full map

### Performance
| Step | Time | RAM |
|---|---|---|
| Load 328K odom poses | ~30s | ~50MB |
| Project 2477 scans | ~90s | ~5GB peak |
| Global voxel downsample | ~15s | ~3GB peak |
| Total | ~2.5 min | ~5GB peak |

---

## Stage 4 — ICP Refinement (In Progress)
**Date:** Pending  
**Status:** 🔵 Next

### Plan
- Use odom pose as **initial guess** for each scan pair
- Run Open3D's point-to-plane ICP between consecutive scan pairs to refine relative transforms
- Accumulate refined transforms into a global trajectory
- Re-project all scans using the ICP-corrected trajectory
- Expected result: sharper walls, less smearing, visible arc artifacts removed

### Why This Matters
The baseline odom map shows clear drift artifacts. ICP refinement (scan-matching) corrects relative drift between adjacent scans, producing a more accurate global map. This is the core SLAM insight.

---

## Stage 5 — Ground Segmentation
**Date:** Pending  
**Status:** ⬜ Queued

### Plan
- Input: `outputs/full_map.pcd` (or ICP-refined map)
- Method: RANSAC plane fitting (pure Python + Open3D)
  - Randomly sample 3 points, fit a plane equation `ax + by + cz + d = 0`
  - Count inliers (points within 5cm of plane) — repeat 1000 iterations
  - Best plane = ground
- Filter: tag all points within `distance_threshold=0.05m` of plane as ground
- Output: `outputs/ground.pcd` + `outputs/obstacles.pcd`

### Expected Outcome
Given Z variation < 5cm in odom, the ground should be easily separable. Elevation map from camera will serve as a sanity check.

---

## Stage 6 — 2D Occupancy Grid
**Date:** Pending  
**Status:** ⬜ Queued

### Plan
- Input: `outputs/obstacles.pcd`
- Project X, Y coordinates of all obstacle points onto a 2D grid
- Resolution: 0.05m (5cm per cell)
- Mark cells: occupied=100, free=0, unknown=-1
- Output: `outputs/occupancy_grid.pgm` + `outputs/occupancy_grid.yaml`
- Format: Compatible with ROS `nav_msgs/OccupancyGrid`

---

## Stage 7 — Semantic Labeling
**Date:** Pending  
**Status:** ⬜ Queued

### Plan — Geometric Track
- DBSCAN clustering on `obstacles.pcd`
- Per-cluster features: height range, bounding box volume, point density, aspect ratio
- Heuristic rules:
  - `height > 2m AND width > 1m` → "wall"
  - `height < 0.3m AND area > 1m²` → "low obstacle"
  - `height 0.5-1.5m AND compact` → "post/pillar"
  - `volume > 10m³` → "large structure"

### Plan — Visual Track
- Extract JPEG frames from `/arm_cam/rgb/compressed`
- Run YOLOv8 (pretrained COCO — detects 80 object classes)
- Associate detected objects with 3D positions via camera projection (approximate)

### Output
- `outputs/semantic_map.json` — per-cluster: position, label, confidence, bbox

---

## Stage 8 — Spatial Memory Database
**Date:** Pending  
**Status:** ⬜ Queued

### Plan
- SQLite database: `outputs/spatial_memory.sqlite`
- Schema: `objects (id, label, x, y, z, confidence, bbox_x1, bbox_y1, bbox_x2, bbox_y2)`
- CLI query tool: `python scripts/query_spatial_memory.py`
  - "what is near (5, 10)?" → spatial proximity query
  - "show all walls" → label filter
  - "how many objects?" → count query

---

## Stage 9 — Documentation & Submission
**Date:** Pending  
**Status:** ⬜ Queued

### Deliverables Checklist
- [ ] Architecture documentation (this README + diagrams)
- [ ] Processing pipeline explanation (inline code comments + PROGRESS.md)
- [ ] Generated map outputs (screenshots/PNG)
- [ ] 3D visualization screenshots
- [ ] Code repository (this repo)
- [ ] Failure analysis and limitations
- [ ] Future scalability roadmap

---

## Running Notes / Gotchas

| Issue | Root Cause | Fix Applied |
|---|---|---|
| `deserialize_cdr` import error | rosbags 0.11.x changed API | Use `reader.deserialize(rawdata, msgtype)` instead |
| Odom header stamps = 0 | Driver bug in recording | Fallback to bag record timestamp |
| Livox per-point timestamps on wrong epoch | Livox hardware clock, not Unix | Use header stamp for sync |
| Matplotlib hangs on 7.8M points | Too many artists to rasterize | Voxel downsample to 150K before plotting |
| `get_typestore('ros2_humble')` fails | Must use Enum: `Stores.ROS2_HUMBLE` | Use `Stores.LATEST` for maximum compat |
