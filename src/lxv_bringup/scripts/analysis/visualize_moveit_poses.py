#!/usr/bin/env python3
"""
Visualize all poses that will be sent to MoveIt for planning.
This shows exactly what waypoints the robot will attempt to reach.
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import sys

def visualize_poses_sent_to_moveit(csv_path, stride=1, save_path=None):
    """
    Visualize the exact poses that will be sent to MoveIt after applying stride.
    This shows what the robot will actually try to reach.
    """
    
    # Load CSV
    df = pd.read_csv(csv_path)
    
    # Create figure
    fig = plt.figure(figsize=(18, 10))
    
    # Color map
    trajectories = df['trajectory'].unique()
    colors = plt.cm.tab10(np.linspace(0, 1, len(trajectories)))
    
    # ========================================
    # 1. 3D View of Poses Sent to MoveIt
    # ========================================
    ax1 = fig.add_subplot(2, 3, 1, projection='3d')
    
    for idx, traj_id in enumerate(trajectories):
        traj_data = df[df['trajectory'] == traj_id].copy()
        
        # Apply stride (keep first, last, and every nth)
        original_len = len(traj_data)
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        # These are the EXACT poses MoveIt will receive
        x = traj_data['x'].values
        y = traj_data['y'].values
        z = traj_data['z'].values
        
        # Plot trajectory
        ax1.plot(x, y, z, 'o-', label=f'{traj_id} (n={len(traj_data)})', 
                color=colors[idx], markersize=6, linewidth=2, alpha=0.7)
        
        # Number each waypoint
        for i in range(len(x)):
            if i % max(1, len(x)//10) == 0 or i == 0 or i == len(x)-1:  # Label every 10th + first + last
                ax1.text(x[i], y[i], z[i], f'{i}', fontsize=8, color=colors[idx])
        
        # Mark start and end
        ax1.scatter(x[0], y[0], z[0], marker='o', s=200, 
                   color=colors[idx], edgecolors='green', linewidths=3,
                   label=f'{traj_id} start' if idx == 0 else '')
        ax1.scatter(x[-1], y[-1], z[-1], marker='s', s=200, 
                   color=colors[idx], edgecolors='red', linewidths=3,
                   label=f'{traj_id} end' if idx == 0 else '')
        
        print(f"\n{traj_id}:")
        print(f"  Original: {original_len} points")
        print(f"  After stride={stride}: {len(traj_data)} points")
        print(f"  MoveIt will plan to {len(traj_data)} poses")
        print(f"  Start: ({x[0]:.3f}, {y[0]:.3f}, {z[0]:.3f})")
        print(f"  End:   ({x[-1]:.3f}, {y[-1]:.3f}, {z[-1]:.3f})")
    
    ax1.set_xlabel('X (m)', fontsize=10)
    ax1.set_ylabel('Y (m)', fontsize=10)
    ax1.set_zlabel('Z (m)', fontsize=10)
    ax1.set_title(f'3D Waypoints Sent to MoveIt\n(stride={stride})', fontsize=12, fontweight='bold')
    ax1.legend(fontsize=8)
    ax1.grid(True, alpha=0.3)
    
    # ========================================
    # 2. XY Plane View with Waypoint Numbers
    # ========================================
    ax2 = fig.add_subplot(2, 3, 2)
    
    for idx, traj_id in enumerate(trajectories):
        traj_data = df[df['trajectory'] == traj_id].copy()
        
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        x = traj_data['x'].values
        y = traj_data['y'].values
        
        ax2.plot(x, y, 'o-', label=traj_id, color=colors[idx], 
                markersize=6, linewidth=2, alpha=0.7)
        
        # Number waypoints
        for i in range(len(x)):
            if i % max(1, len(x)//10) == 0 or i == 0 or i == len(x)-1:
                ax2.annotate(f'{i}', (x[i], y[i]), fontsize=7, 
                           color=colors[idx], xytext=(3, 3),
                           textcoords='offset points')
        
        # Mark start/end
        ax2.scatter(x[0], y[0], marker='o', s=150, 
                   color=colors[idx], edgecolors='green', linewidths=2)
        ax2.scatter(x[-1], y[-1], marker='s', s=150, 
                   color=colors[idx], edgecolors='red', linewidths=2)
    
    ax2.set_xlabel('X (m)', fontsize=10)
    ax2.set_ylabel('Y (m)', fontsize=10)
    ax2.set_title(f'XY Plane View\n○=start, □=end', fontsize=12, fontweight='bold')
    ax2.legend(fontsize=8)
    ax2.grid(True, alpha=0.3)
    ax2.axis('equal')
    
    # ========================================
    # 3. XZ Plane View
    # ========================================
    ax3 = fig.add_subplot(2, 3, 3)
    
    for idx, traj_id in enumerate(trajectories):
        traj_data = df[df['trajectory'] == traj_id].copy()
        
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        x = traj_data['x'].values
        z = traj_data['z'].values
        
        ax3.plot(x, z, 'o-', label=traj_id, color=colors[idx], 
                markersize=6, linewidth=2, alpha=0.7)
        
        ax3.scatter(x[0], z[0], marker='o', s=150, 
                   color=colors[idx], edgecolors='green', linewidths=2)
        ax3.scatter(x[-1], z[-1], marker='s', s=150, 
                   color=colors[idx], edgecolors='red', linewidths=2)
    
    ax3.set_xlabel('X (m)', fontsize=10)
    ax3.set_ylabel('Z (m)', fontsize=10)
    ax3.set_title(f'XZ Plane View\n(Side View)', fontsize=12, fontweight='bold')
    ax3.legend(fontsize=8)
    ax3.grid(True, alpha=0.3)
    
    # ========================================
    # 4. Waypoint Spacing Analysis
    # ========================================
    ax4 = fig.add_subplot(2, 3, 4)
    
    for idx, traj_id in enumerate(trajectories):
        traj_data = df[df['trajectory'] == traj_id].copy()
        
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        if len(traj_data) > 1:
            x = traj_data['x'].values
            y = traj_data['y'].values
            z = traj_data['z'].values
            
            # Calculate distances between consecutive waypoints
            dx = np.diff(x)
            dy = np.diff(y)
            dz = np.diff(z)
            distances = np.sqrt(dx**2 + dy**2 + dz**2)
            
            ax4.plot(range(len(distances)), distances, 'o-', 
                    label=f'{traj_id} (mean={distances.mean()*1000:.1f}mm)', 
                    color=colors[idx], markersize=5, alpha=0.7)
            
            # Show planning complexity estimate
            print(f"\n  Distance statistics:")
            print(f"    Mean spacing: {distances.mean()*1000:.2f} mm")
            print(f"    Max spacing:  {distances.max()*1000:.2f} mm")
            print(f"    Min spacing:  {distances.min()*1000:.2f} mm")
    
    ax4.set_xlabel('Waypoint Segment', fontsize=10)
    ax4.set_ylabel('Distance (m)', fontsize=10)
    ax4.set_title('Distance Between Consecutive Waypoints', fontsize=12, fontweight='bold')
    ax4.legend(fontsize=8)
    ax4.grid(True, alpha=0.3)
    
    # ========================================
    # 5. Position Components per Waypoint
    # ========================================
    ax5 = fig.add_subplot(2, 3, 5)
    
    for idx, traj_id in enumerate(trajectories):
        traj_data = df[df['trajectory'] == traj_id].copy()
        
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        waypoints = np.arange(len(traj_data))
        
        ax5.plot(waypoints, traj_data['x'], 'o-', 
                label=f'{traj_id} X', color=colors[idx], 
                markersize=4, alpha=0.7, linewidth=1.5)
        ax5.plot(waypoints, traj_data['y'], 's-', 
                label=f'{traj_id} Y', color=colors[idx], 
                markersize=4, alpha=0.5, linewidth=1)
        ax5.plot(waypoints, traj_data['z'], '^-', 
                label=f'{traj_id} Z', color=colors[idx], 
                markersize=4, alpha=0.3, linewidth=1)
    
    ax5.set_xlabel('Waypoint Index', fontsize=10)
    ax5.set_ylabel('Position (m)', fontsize=10)
    ax5.set_title('Position Components per Waypoint', fontsize=12, fontweight='bold')
    ax5.legend(fontsize=7, ncol=2)
    ax5.grid(True, alpha=0.3)
    
    # ========================================
    # 6. Planning Complexity Summary
    # ========================================
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.axis('off')
    
    # Calculate summary statistics
    summary_text = f"MOVEIT PLANNING SUMMARY (stride={stride})\n"
    summary_text += "="*50 + "\n\n"
    
    total_waypoints = 0
    for idx, traj_id in enumerate(trajectories):
        traj_data = df[df['trajectory'] == traj_id].copy()
        original_len = len(traj_data)
        
        if stride > 1:
            indices = list(range(0, len(traj_data), stride))
            if len(traj_data) - 1 not in indices:
                indices.append(len(traj_data) - 1)
            traj_data = traj_data.iloc[indices].reset_index(drop=True)
        
        waypoint_count = len(traj_data)
        total_waypoints += waypoint_count
        
        # Calculate path properties
        x, y, z = traj_data['x'].values, traj_data['y'].values, traj_data['z'].values
        if len(traj_data) > 1:
            dx, dy, dz = np.diff(x), np.diff(y), np.diff(z)
            distances = np.sqrt(dx**2 + dy**2 + dz**2)
            path_length = distances.sum()
            avg_spacing = distances.mean()
            
            summary_text += f"{traj_id}:\n"
            summary_text += f"  Original:  {original_len} points\n"
            summary_text += f"  Subsampled: {waypoint_count} waypoints\n"
            summary_text += f"  Reduction: {100*(1-waypoint_count/original_len):.1f}%\n"
            summary_text += f"  Path length: {path_length:.3f} m\n"
            summary_text += f"  Avg spacing: {avg_spacing*1000:.1f} mm\n"
            summary_text += "\n"
    
    summary_text += f"TOTAL WAYPOINTS: {total_waypoints}\n"
    summary_text += "="*50 + "\n\n"
    
    # Execution mode notes
    summary_text += "EXECUTION MODES:\n\n"
    summary_text += "Point-by-point:\n"
    summary_text += f"  • Plans {total_waypoints} separate motions\n"
    summary_text += f"  • Est. time: {total_waypoints * 3 / 60:.1f}-{total_waypoints * 10 / 60:.1f} min\n"
    summary_text += "  • Motion: Jerky (stops at each point)\n\n"
    
    summary_text += "Cartesian:\n"
    summary_text += f"  • Plans {len(trajectories)} smooth trajectories\n"
    summary_text += "  • Est. time: 30-90 seconds\n"
    summary_text += "  • Motion: Smooth and continuous\n\n"
    
    summary_text += "RECOMMENDATION:\n"
    if total_waypoints > 100:
        summary_text += "  ⚠️  Use cartesian execution!\n"
        summary_text += "  ⚠️  Or increase stride further\n"
    elif total_waypoints > 50:
        summary_text += "  ✓ Good for cartesian execution\n"
    else:
        summary_text += "  ✓ Good waypoint density\n"
    
    ax6.text(0.05, 0.95, summary_text, 
            transform=ax6.transAxes,
            fontsize=9,
            verticalalignment='top',
            fontfamily='monospace',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))
    
    plt.tight_layout()
    
    # Save if requested
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"\n✓ Saved visualization to: {save_path}")
    
    plt.show()
    
    # Print summary
    print(f"\n{'='*70}")
    print(f"SUMMARY: MoveIt will receive {total_waypoints} total waypoints")
    print(f"{'='*70}\n")

if __name__ == "__main__":
    csv_path = "/home/jordan/my_ros2_ws/outputs/se3_promp_twothirds.csv"
    output_dir = "/home/jordan/my_ros2_ws/outputs"
    
    # Get stride from command line
    stride = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    
    print(f"\n{'='*70}")
    print(f"VISUALIZING POSES SENT TO MOVEIT (stride={stride})")
    print(f"{'='*70}")
    
    save_path = f"{output_dir}/moveit_waypoints_stride{stride}.png"
    visualize_poses_sent_to_moveit(csv_path, stride, save_path)
