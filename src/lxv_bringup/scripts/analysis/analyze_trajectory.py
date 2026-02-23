#!/usr/bin/env python3
"""
Analyze trajectory execution and generate diagnostic plots.
This script helps understand:
1. Point density and spacing issues
2. Orientation consistency
3. Position jumps or discontinuities
4. Overall trajectory structure
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import sys
import os

def quaternion_to_euler(qw, qx, qy, qz):
    """Convert quaternion to euler angles (roll, pitch, yaw)"""
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (qw * qx + qy * qz)
    cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
    roll = np.arctan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2 * (qw * qy - qz * qx)
    pitch = np.where(np.abs(sinp) >= 1,
                     np.copysign(np.pi / 2, sinp),
                     np.arcsin(sinp))
    
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (qw * qz + qx * qy)
    cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    
    return roll, pitch, yaw

def analyze_trajectory(csv_path, stride=1):
    """Analyze trajectory from CSV file"""
    
    print(f"\n{'='*70}")
    print(f"TRAJECTORY ANALYSIS: {os.path.basename(csv_path)}")
    print(f"{'='*70}\n")
    
    # Load CSV
    df = pd.read_csv(csv_path)
    
    # Basic info
    print(f"Total rows: {len(df)}")
    print(f"Columns: {', '.join(df.columns.tolist())}")
    print(f"Trajectories: {df['trajectory'].unique().tolist()}")
    print(f"Applied stride: {stride}")
    
    # Group by trajectory
    trajectories = []
    for traj_id in df['trajectory'].unique():
        traj_data = df[df['trajectory'] == traj_id].copy()
        
        # Apply stride (keep first, last, and every nth)
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        trajectories.append({
            'id': traj_id,
            'data': traj_data,
            'n_points': len(traj_data)
        })
    
    print(f"\nTrajectory breakdown:")
    for traj in trajectories:
        print(f"  {traj['id']}: {traj['n_points']} points (after stride={stride})")
    
    # Analyze each trajectory
    for traj in trajectories:
        print(f"\n{'─'*70}")
        print(f"Analyzing: {traj['id']}")
        print(f"{'─'*70}")
        
        data = traj['data']
        
        # Position statistics
        print("\nPosition Statistics:")
        print(f"  X: min={data['x'].min():.4f}, max={data['x'].max():.4f}, range={data['x'].max()-data['x'].min():.4f}")
        print(f"  Y: min={data['y'].min():.4f}, max={data['y'].max():.4f}, range={data['y'].max()-data['y'].min():.4f}")
        print(f"  Z: min={data['z'].min():.4f}, max={data['z'].max():.4f}, range={data['z'].max()-data['z'].min():.4f}")
        
        # Calculate distances between consecutive points
        if len(data) > 1:
            dx = np.diff(data['x'].values)
            dy = np.diff(data['y'].values)
            dz = np.diff(data['z'].values)
            distances = np.sqrt(dx**2 + dy**2 + dz**2)
            
            print("\nPoint-to-point distances:")
            print(f"  Mean: {distances.mean():.6f} m")
            print(f"  Std:  {distances.std():.6f} m")
            print(f"  Min:  {distances.min():.6f} m")
            print(f"  Max:  {distances.max():.6f} m")
            print(f"  Total path length: {distances.sum():.4f} m")
            
            # Check for large jumps
            threshold = distances.mean() + 3 * distances.std()
            large_jumps = np.where(distances > threshold)[0]
            if len(large_jumps) > 0:
                print(f"\n  WARNING: {len(large_jumps)} large jumps detected (>{threshold:.6f}m):")
                for idx in large_jumps[:5]:  # Show first 5
                    print(f"    Point {idx} → {idx+1}: {distances[idx]:.6f} m")
        
        # Orientation analysis
        print("\nOrientation Statistics (from quaternions):")
        rolls, pitches, yaws = quaternion_to_euler(
            data['qw'].values, data['qx'].values, 
            data['qy'].values, data['qz'].values
        )
        
        print(f"  Roll:  min={np.rad2deg(rolls.min()):.2f}°, max={np.rad2deg(rolls.max()):.2f}°, std={np.rad2deg(rolls.std()):.2f}°")
        print(f"  Pitch: min={np.rad2deg(pitches.min()):.2f}°, max={np.rad2deg(pitches.max()):.2f}°, std={np.rad2deg(pitches.std()):.2f}°")
        print(f"  Yaw:   min={np.rad2deg(yaws.min()):.2f}°, max={np.rad2deg(yaws.max()):.2f}°, std={np.rad2deg(yaws.std()):.2f}°")
        
        # Check orientation changes
        if len(data) > 1:
            droll = np.rad2deg(np.abs(np.diff(rolls)))
            dpitch = np.rad2deg(np.abs(np.diff(pitches)))
            dyaw = np.rad2deg(np.abs(np.diff(yaws)))
            
            print(f"\nOrientation changes between consecutive points:")
            print(f"  Roll:  mean={droll.mean():.2f}°, max={droll.max():.2f}°")
            print(f"  Pitch: mean={dpitch.mean():.2f}°, max={dpitch.max():.2f}°")
            print(f"  Yaw:   mean={dyaw.mean():.2f}°, max={dyaw.max():.2f}°")
    
    return trajectories, df

def create_diagnostic_plots(trajectories, df, output_dir, stride=1):
    """Create comprehensive diagnostic plots"""
    
    print(f"\n{'='*70}")
    print("GENERATING DIAGNOSTIC PLOTS")
    print(f"{'='*70}\n")
    
    # Create figure with multiple subplots
    fig = plt.figure(figsize=(20, 12))
    
    # Color map for different trajectories
    colors = plt.cm.tab10(np.linspace(0, 1, len(trajectories)))
    
    # ========================================
    # 1. 3D Trajectory Plot
    # ========================================
    ax1 = fig.add_subplot(2, 3, 1, projection='3d')
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        ax1.plot(data['x'], data['y'], data['z'], 
                'o-', label=traj['id'], color=colors[idx], 
                markersize=3, linewidth=1, alpha=0.7)
        
        # Mark start and end
        ax1.scatter(data['x'].iloc[0], data['y'].iloc[0], data['z'].iloc[0],
                   marker='o', s=100, color=colors[idx], edgecolors='green', linewidths=2)
        ax1.scatter(data['x'].iloc[-1], data['y'].iloc[-1], data['z'].iloc[-1],
                   marker='s', s=100, color=colors[idx], edgecolors='red', linewidths=2)
    
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_zlabel('Z (m)')
    ax1.set_title(f'3D Trajectory (stride={stride})\n○ = start, □ = end')
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    
    # ========================================
    # 2. Position vs Time
    # ========================================
    ax2 = fig.add_subplot(2, 3, 2)
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        ax2.plot(data['t'], data['x'], 'o-', label=f"{traj['id']} X", 
                color=colors[idx], alpha=0.7, markersize=2)
        ax2.plot(data['t'], data['y'], 's-', label=f"{traj['id']} Y", 
                color=colors[idx], alpha=0.5, markersize=2)
        ax2.plot(data['t'], data['z'], '^-', label=f"{traj['id']} Z", 
                color=colors[idx], alpha=0.3, markersize=2)
    
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Position (m)')
    ax2.set_title(f'Position Components vs Time (stride={stride})')
    ax2.legend(fontsize=8)
    ax2.grid(True, alpha=0.3)
    
    # ========================================
    # 3. Point Density (distance between consecutive points)
    # ========================================
    ax3 = fig.add_subplot(2, 3, 3)
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        if len(data) > 1:
            dx = np.diff(data['x'].values)
            dy = np.diff(data['y'].values)
            dz = np.diff(data['z'].values)
            distances = np.sqrt(dx**2 + dy**2 + dz**2)
            
            ax3.plot(distances, 'o-', label=traj['id'], 
                    color=colors[idx], markersize=3, alpha=0.7)
    
    ax3.set_xlabel('Point Index')
    ax3.set_ylabel('Distance to Next Point (m)')
    ax3.set_title('Point Spacing (Density Check)')
    ax3.legend()
    ax3.grid(True, alpha=0.3)
    ax3.axhline(y=0.01, color='r', linestyle='--', alpha=0.5, label='1cm reference')
    
    # ========================================
    # 4. Orientation (Euler angles)
    # ========================================
    ax4 = fig.add_subplot(2, 3, 4)
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        rolls, pitches, yaws = quaternion_to_euler(
            data['qw'].values, data['qx'].values,
            data['qy'].values, data['qz'].values
        )
        
        ax4.plot(data['t'], np.rad2deg(rolls), 'o-', 
                label=f"{traj['id']} Roll", color=colors[idx], 
                markersize=2, alpha=0.7)
        ax4.plot(data['t'], np.rad2deg(pitches), 's-', 
                label=f"{traj['id']} Pitch", color=colors[idx], 
                markersize=2, alpha=0.5)
        ax4.plot(data['t'], np.rad2deg(yaws), '^-', 
                label=f"{traj['id']} Yaw", color=colors[idx], 
                markersize=2, alpha=0.3)
    
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Angle (degrees)')
    ax4.set_title('Orientation vs Time')
    ax4.legend(fontsize=8)
    ax4.grid(True, alpha=0.3)
    
    # ========================================
    # 5. XY Plane View
    # ========================================
    ax5 = fig.add_subplot(2, 3, 5)
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        ax5.plot(data['x'], data['y'], 'o-', label=traj['id'], 
                color=colors[idx], markersize=3, alpha=0.7)
        
        # Mark waypoints
        ax5.scatter(data['x'].iloc[0], data['y'].iloc[0],
                   marker='o', s=100, color=colors[idx], edgecolors='green', linewidths=2)
        ax5.scatter(data['x'].iloc[-1], data['y'].iloc[-1],
                   marker='s', s=100, color=colors[idx], edgecolors='red', linewidths=2)
    
    ax5.set_xlabel('X (m)')
    ax5.set_ylabel('Y (m)')
    ax5.set_title(f'XY Plane View (stride={stride})\n○ = start, □ = end')
    ax5.legend()
    ax5.grid(True, alpha=0.3)
    ax5.axis('equal')
    
    # ========================================
    # 6. Velocity Profile (approximate)
    # ========================================
    ax6 = fig.add_subplot(2, 3, 6)
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        if len(data) > 1:
            dx = np.diff(data['x'].values)
            dy = np.diff(data['y'].values)
            dz = np.diff(data['z'].values)
            dt = np.diff(data['t'].values)
            
            # Avoid division by zero
            dt = np.where(dt == 0, 1e-6, dt)
            
            velocities = np.sqrt(dx**2 + dy**2 + dz**2) / dt
            
            ax6.plot(data['t'].values[:-1], velocities, 'o-', 
                    label=traj['id'], color=colors[idx], 
                    markersize=3, alpha=0.7)
    
    ax6.set_xlabel('Time (s)')
    ax6.set_ylabel('Velocity (m/s)')
    ax6.set_title('Approximate Velocity Profile')
    ax6.legend()
    ax6.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Save figure
    output_path = os.path.join(output_dir, 'trajectory_analysis.png')
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"Saved plot to: {output_path}")
    
    # ========================================
    # Create detailed per-pose plot
    # ========================================
    fig2, axes = plt.subplots(3, 1, figsize=(16, 12))
    
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        point_indices = np.arange(len(data))
        
        # Position components
        axes[0].plot(point_indices, data['x'], 'o-', label=f"{traj['id']} X", 
                    color=colors[idx], markersize=4, alpha=0.7)
        axes[0].plot(point_indices, data['y'], 's-', label=f"{traj['id']} Y", 
                    color=colors[idx], markersize=4, alpha=0.5)
        axes[0].plot(point_indices, data['z'], '^-', label=f"{traj['id']} Z", 
                    color=colors[idx], markersize=4, alpha=0.3)
        
        # Quaternion components
        axes[1].plot(point_indices, data['qw'], 'o-', label=f"{traj['id']} qw", 
                    color=colors[idx], markersize=3, alpha=0.8)
        axes[1].plot(point_indices, data['qx'], 's-', label=f"{traj['id']} qx", 
                    color=colors[idx], markersize=3, alpha=0.6)
        axes[1].plot(point_indices, data['qy'], '^-', label=f"{traj['id']} qy", 
                    color=colors[idx], markersize=3, alpha=0.4)
        axes[1].plot(point_indices, data['qz'], 'v-', label=f"{traj['id']} qz", 
                    color=colors[idx], markersize=3, alpha=0.2)
        
        # Distance between consecutive points
        if len(data) > 1:
            dx = np.diff(data['x'].values)
            dy = np.diff(data['y'].values)
            dz = np.diff(data['z'].values)
            distances = np.sqrt(dx**2 + dy**2 + dz**2)
            
            axes[2].plot(point_indices[:-1], distances, 'o-', 
                        label=traj['id'], color=colors[idx], 
                        markersize=4, alpha=0.7)
    
    axes[0].set_xlabel('Waypoint Index')
    axes[0].set_ylabel('Position (m)')
    axes[0].set_title(f'Position Components per Waypoint (stride={stride})')
    axes[0].legend(fontsize=9)
    axes[0].grid(True, alpha=0.3)
    
    axes[1].set_xlabel('Waypoint Index')
    axes[1].set_ylabel('Quaternion Value')
    axes[1].set_title('Orientation Quaternion Components per Waypoint')
    axes[1].legend(fontsize=9)
    axes[1].grid(True, alpha=0.3)
    
    axes[2].set_xlabel('Waypoint Index')
    axes[2].set_ylabel('Distance (m)')
    axes[2].set_title('Distance Between Consecutive Waypoints')
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    output_path2 = os.path.join(output_dir, 'trajectory_waypoints_detail.png')
    plt.savefig(output_path2, dpi=150, bbox_inches='tight')
    print(f"Saved plot to: {output_path2}")
    
    plt.show()

def diagnose_issues(trajectories):
    """Provide diagnostic feedback on potential issues"""
    
    print(f"\n{'='*70}")
    print("DIAGNOSTIC SUMMARY")
    print(f"{'='*70}\n")
    
    issues = []
    warnings = []
    
    for traj in trajectories:
        data = traj['data']
        traj_id = traj['id']
        
        # Check 1: Too many points
        if len(data) > 100:
            issues.append(f"⚠️  {traj_id}: Very dense trajectory ({len(data)} points). "
                         f"Consider using stride=10 or stride=20 to reduce load on MoveIt.")
        
        # Check 2: Point spacing
        if len(data) > 1:
            dx = np.diff(data['x'].values)
            dy = np.diff(data['y'].values)
            dz = np.diff(data['z'].values)
            distances = np.sqrt(dx**2 + dy**2 + dz**2)
            
            if distances.mean() < 0.005:  # Less than 5mm
                issues.append(f"⚠️  {traj_id}: Points are very close together (avg {distances.mean()*1000:.2f}mm). "
                             f"This can cause excessive planning overhead.")
            
            if distances.max() > 0.1:  # More than 10cm
                warnings.append(f"⚠️  {traj_id}: Large jumps detected (max {distances.max()*100:.2f}cm). "
                               f"MoveIt may fail to plan between distant points.")
        
        # Check 3: Orientation changes
        rolls, pitches, yaws = quaternion_to_euler(
            data['qw'].values, data['qx'].values,
            data['qy'].values, data['qz'].values
        )
        
        if len(data) > 1:
            droll = np.rad2deg(np.abs(np.diff(rolls)))
            dpitch = np.rad2deg(np.abs(np.diff(pitches)))
            dyaw = np.rad2deg(np.abs(np.diff(yaws)))
            
            max_angle_change = max(droll.max(), dpitch.max(), dyaw.max())
            if max_angle_change > 30:
                warnings.append(f"⚠️  {traj_id}: Large orientation changes (max {max_angle_change:.1f}°). "
                               f"May cause planning difficulties.")
        
        # Check 4: Quaternion normalization
        qnorms = np.sqrt(data['qw']**2 + data['qx']**2 + data['qy']**2 + data['qz']**2)
        if not np.allclose(qnorms, 1.0, atol=0.01):
            issues.append(f"⚠️  {traj_id}: Quaternions not normalized! (range: {qnorms.min():.4f} to {qnorms.max():.4f})")
    
    # Print findings
    if not issues and not warnings:
        print("✅ No critical issues detected!")
        print("\nTrajectory appears well-formed for MoveIt execution.")
    else:
        if issues:
            print("CRITICAL ISSUES:")
            for issue in issues:
                print(f"  {issue}\n")
        
        if warnings:
            print("WARNINGS:")
            for warning in warnings:
                print(f"  {warning}\n")
    
    # Recommendations
    print("\nRECOMMENDATIONS:")
    print("="*70)
    
    total_points = sum(len(t['data']) for t in trajectories)
    if total_points > 200:
        print(f"🔧 Use stride parameter to reduce point density:")
        print(f"   Current: {total_points} total points")
        print(f"   Suggested strides:")
        for s in [5, 10, 20]:
            approx_points = total_points // s
            if approx_points >= 20:
                print(f"     stride={s} → ~{approx_points} points")
    
    print(f"\n🔧 If MoveIt planning fails frequently:")
    print(f"   1. Increase stride to reduce waypoint density")
    print(f"   2. Increase planning_time (currently 10.0s in code)")
    print(f"   3. Check for collision obstacles")
    print(f"   4. Verify all poses are reachable")
    
    print(f"\n🔧 If execution is jerky or stops between points:")
    print(f"   1. This is expected - your code plans to each pose individually")
    print(f"   2. Consider using MoveIt's cartesian path planning for smoother motion")
    print(f"   3. Or use trajectory interpolation to create smoother paths")

if __name__ == "__main__":
    # Configuration
    csv_path = "/home/jordan/my_ros2_ws/outputs/se3_promp_twothirds.csv"
    output_dir = "/home/jordan/my_ros2_ws/outputs"
    stride = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    
    # Run analysis
    trajectories, df = analyze_trajectory(csv_path, stride)
    create_diagnostic_plots(trajectories, df, output_dir, stride)
    diagnose_issues(trajectories)
    
    print(f"\n{'='*70}")
    print("ANALYSIS COMPLETE")
    print(f"{'='*70}\n")
