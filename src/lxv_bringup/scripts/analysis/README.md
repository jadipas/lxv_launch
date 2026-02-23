# Analysis Scripts (scripts/analysis/)

This directory contains Python scripts for analyzing robot trajectories, experiments, and motion data.

## Files

### `analyze_trajectory.py`
**Purpose:** Analyze recorded trajectory data and extract metrics

**Features:**
- Load trajectory data from CSV/JSON files
- Compute motion statistics:
  - Velocity profiles
  - Acceleration profiles
  - Jerk analysis
  - Path length and smoothness
- Generate plots and visualizations
- Export analysis results

**Usage:**
```bash
# Analyze trajectory file
python3 analyze_trajectory.py --input trajectory.csv --output analysis_results/

# Analyze with specific metrics
python3 analyze_trajectory.py --input trajectory.csv \
  --metrics velocity,acceleration,jerk \
  --plot
```

**Input Format:**
Expects CSV files with columns:
```
trajectory,sample_idx,t,x,y,z,roll,pitch,yaw,qw,qx,qy,qz
```

**Outputs:**
- Statistical summary (mean, std, max velocities, etc.)
- Plots (velocity vs time, acceleration profiles, etc.)
- JSON report with all metrics

---

### `visualize_moveit_poses.py`
**Purpose:** Visualize robot poses and trajectories in 3D

**Features:**
- Load poses from various formats (CSV, YAML, JSON)
- 3D visualization using matplotlib
- Show multiple trajectories simultaneously
- Compare planned vs executed paths
- Export visualization as images/animations

**Usage:**
```bash
# Visualize single trajectory
python3 visualize_moveit_poses.py --file trajectory.csv

# Compare multiple trajectories
python3 visualize_moveit_poses.py \
  --files planned.csv executed.csv \
  --labels "Planned" "Executed" \
  --save comparison.png

# Animate trajectory
python3 visualize_moveit_poses.py --file trajectory.csv --animate
```

**Visualization Options:**
- Show coordinate frames at each pose
- Color code by velocity/time
- Show waypoint connections
- Display workspace boundaries
- Export to various formats (PNG, PDF, MP4 for animations)

---

## Common Analysis Workflows

### 1. Trajectory Quality Assessment
```bash
# Record trajectory during execution
ros2 bag record /robot_state /joint_states

# Convert bag to CSV
python3 bag_to_csv.py recorded_data.bag trajectory.csv

# Analyze quality
python3 analyze_trajectory.py --input trajectory.csv --plot

# Visualize
python3 visualize_moveit_poses.py --file trajectory.csv
```

### 2. Experiment Comparison
```bash
# Analyze multiple experimental runs
for file in experiments/*.csv; do
    python3 analyze_trajectory.py --input $file --output results/$(basename $file .csv)/
done

# Compare visualizations
python3 visualize_moveit_poses.py --files experiments/*.csv --compare
```

### 3. Performance Benchmarking
```bash
# Batch analysis with statistical comparison
python3 analyze_trajectory.py --batch experiments/ \
  --compare \
  --metrics execution_time,path_length,smoothness \
  --export-stats benchmark_results.json
```

## Dependencies

```bash
pip install numpy pandas matplotlib scipy PyYAML
```

For ROS integration:
```bash
pip install rclpy geometry_msgs
```

## Output Directories

Analysis scripts create organized output:
```
outputs/
├── trajectory_name/
│   ├── plots/
│   │   ├── velocity_profile.png
│   │   ├── acceleration_profile.png
│   │   └── path_3d.png
│   ├── metrics.json
│   └── summary.txt
```

## Adding New Analysis Scripts

When adding new analysis scripts:
1. Place in `scripts/analysis/`
2. Document in this README
3. Follow naming convention: `analyze_*.py` or `visualize_*.py`
4. Include `--help` option with argparse
5. Handle standard input formats (CSV with trajectory columns)
