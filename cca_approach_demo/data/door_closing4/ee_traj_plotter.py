import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
import argparse
import os

# Font size constants
TITLE_FONTSIZE = 16
AXIS_LABEL_FONTSIZE = 13
TICK_LABEL_FONTSIZE = 11
LEGEND_FONTSIZE = 11
COLORBAR_LABEL_FONTSIZE = 11

# Font weight
TITLE_FONTWEIGHT = 'bold'
AXIS_LABEL_FONTWEIGHT = 'bold'

# Plot styling constants
LINE_WIDTH = 2.5
SCATTER_SIZE = 60
ALPHA_SCATTER = 0.8
ALPHA_LINE = 0.6
GRID_ALPHA = 0.25
GRID_LINESTYLE = '--'
GRID_LINEWIDTH = 0.5

# Color scheme
COLOR_ACTUAL = '#1f77b4'  # Professional blue
COLOR_PREDICTED = '#d62728'  # Professional red
COLOR_ERROR = '#2ca02c'  # Professional green
CMAP_ACTUAL = 'viridis'
CMAP_PREDICTED = 'plasma'

# Figure styling
FIGURE_FACECOLOR = 'white'
AXES_FACECOLOR = '#f8f9fa'  # Light gray background

# Parse command line arguments
parser = argparse.ArgumentParser(description='Plot End-Effector Trajectories from CSV files.')
parser.add_argument('--planning_group', type=str, default='', help='Specify the planning group to use (e.g., mobile_body_and_arm_robot_and_gripper or arm_robot_and_gripper)')
args = parser.parse_args()

if args.planning_group!='mobile_body_and_arm' and args.planning_group!='arm':
    # throw error and exit
    print("Error: planning_group argument must be either 'mobile_body_and_arm' or 'arm'")
    exit(1)
planning_group = args.planning_group

# Read the CSV files
act_file = [f for f in os.listdir('.') if f.startswith(f'act_tf_and_joint_states_data_{planning_group}_robot_and_gripper_') and f.endswith('.csv')][0]
pred_file = [f for f in os.listdir('.') if f.startswith(f'pred_tf_and_joint_states_data_{planning_group}_robot_and_gripper_') and f.endswith('.csv')][0]
df_act = pd.read_csv(act_file)
df_pred = pd.read_csv(pred_file)

# Extract Predicted EE position coordinates (do this first)
x_pred = df_pred['Pred EE x'].values
y_pred = df_pred['Pred EE y'].values
z_pred = df_pred['Pred EE z'].values

# Extract Actual EE position coordinates
x_act_full = df_act['Act EE x'].values
y_act_full = df_act['Act EE y'].values
z_act_full = df_act['Act EE z'].values

# Stack coordinates for distance calculations
L1_full = np.column_stack([x_act_full, y_act_full, z_act_full])  # Full actual trajectory
L2 = np.column_stack([x_pred, y_pred, z_pred])  # Predicted trajectory

# Find the actual trajectory points corresponding to first and last predicted points
first_pred_point = L2[0, :]
last_pred_point = L2[-1, :]

# Calculate distances from all actual points to first and last predicted points
distances_to_first = np.sqrt(np.sum((L1_full - first_pred_point)**2, axis=1))
distances_to_last = np.sqrt(np.sum((L1_full - last_pred_point)**2, axis=1))

# Find closest actual points
first_actual_idx = np.argmin(distances_to_first)
last_actual_idx = np.argmin(distances_to_last)

# Trim the actual trajectory
print(f"\nTrimming actual trajectory from index {first_actual_idx} to {last_actual_idx}")
print(f"Original actual trajectory length: {len(x_act_full)}")
df_act = df_act.iloc[first_actual_idx:last_actual_idx+1].copy()
print(f"Trimmed actual trajectory length: {len(df_act)}")

# Extract trimmed actual trajectory
x_act = df_act['Act EE x'].values
y_act = df_act['Act EE y'].values
z_act = df_act['Act EE z'].values

# Compute error metrics using interpolated distance method
L1 = np.column_stack([x_act, y_act, z_act])  # Trimmed actual trajectory

distances = np.zeros(len(L2))
for i in range(len(L2)):
    point_to_find = L2[i, :]
    
    # Calculate Euclidean distances to all points in L1
    distances_to_L1 = np.sqrt(np.sum((L1 - point_to_find)**2, axis=1))
    
    # Find the two closest points in L1
    min_indices = np.argpartition(distances_to_L1, min(2, len(distances_to_L1)))[:min(2, len(distances_to_L1))]
    closest_points = L1[min_indices, :]
    
    if len(closest_points) == 1:
        # Only one point, use direct distance
        distances[i] = distances_to_L1[min_indices[0]]
    else:
        # Interpolate between the two closest points
        t = np.linspace(0, 1, 100)
        interpolated_points = closest_points[0] + np.outer(t, (closest_points[1] - closest_points[0]))
        
        # Calculate distances to all interpolated points
        distances_to_interpolated = np.sqrt(np.sum((interpolated_points - point_to_find)**2, axis=1))
        
        # Store the minimum distance
        distances[i] = np.min(distances_to_interpolated)

position_error = distances

print("\nError Metrics:")
print(f"Mean position error: {np.mean(position_error):.4f} m")
print(f"Max position error: {np.max(position_error):.4f} m")
print(f"Min position error: {np.min(position_error):.4f} m")
print(f"RMS position error: {np.sqrt(np.mean(position_error**2)):.4f} m")

# Create a 3D plot
fig = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
fig.suptitle('End-Effector Trajectory Analysis', fontsize=TITLE_FONTSIZE+2, fontweight='bold', y=0.995)

# 3D trajectory plot
ax1 = fig.add_subplot(221, projection='3d', facecolor=AXES_FACECOLOR)
# Plot actual trajectory
scatter_act = ax1.scatter(x_act, y_act, z_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, 
                         s=SCATTER_SIZE, label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax1.plot(x_act, y_act, z_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
# Plot predicted trajectory
scatter_pred = ax1.scatter(x_pred, y_pred, z_pred, c=df_pred['Timestamp'], cmap=CMAP_PREDICTED, 
                          s=SCATTER_SIZE, label='Predicted', alpha=ALPHA_SCATTER, marker='^', 
                          edgecolors='black', linewidth=0.5)
ax1.plot(x_pred, y_pred, z_pred, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax1.set_xlabel('X Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.set_ylabel('Y Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.set_zlabel('Z Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.set_title('3D Trajectory', fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
ax1.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax1.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax1.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
cbar = plt.colorbar(scatter_act, ax=ax1, label='Timestamp', pad=0.1, shrink=0.8)
cbar.ax.tick_params(labelsize=TICK_LABEL_FONTSIZE)

# XY plane view
ax2 = fig.add_subplot(222, facecolor=AXES_FACECOLOR)
ax2.scatter(x_act, y_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, s=SCATTER_SIZE, 
           label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax2.plot(x_act, y_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax2.scatter(x_pred, y_pred, c=df_pred['Timestamp'], cmap=CMAP_PREDICTED, s=SCATTER_SIZE, 
           label='Predicted', alpha=ALPHA_SCATTER, marker='^', edgecolors='black', linewidth=0.5)
ax2.plot(x_pred, y_pred, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax2.set_xlabel('X Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax2.set_ylabel('Y Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax2.set_title('XY Plane View', fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
ax2.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax2.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax2.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax2.axis('equal')
ax2.spines['top'].set_visible(False)
ax2.spines['right'].set_visible(False)

# XZ plane view
ax3 = fig.add_subplot(223, facecolor=AXES_FACECOLOR)
ax3.scatter(x_act, z_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, s=SCATTER_SIZE, 
           label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax3.plot(x_act, z_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax3.scatter(x_pred, z_pred, c=df_pred['Timestamp'], cmap=CMAP_PREDICTED, s=SCATTER_SIZE, 
           label='Predicted', alpha=ALPHA_SCATTER, marker='^', edgecolors='black', linewidth=0.5)
ax3.plot(x_pred, z_pred, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax3.set_xlabel('X Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax3.set_ylabel('Z Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax3.set_title('XZ Plane View', fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
ax3.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax3.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax3.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax3.axis('equal')
ax3.spines['top'].set_visible(False)
ax3.spines['right'].set_visible(False)

# YZ plane view
ax4 = fig.add_subplot(224, facecolor=AXES_FACECOLOR)
ax4.scatter(y_act, z_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, s=SCATTER_SIZE, 
           label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax4.plot(y_act, z_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax4.scatter(y_pred, z_pred, c=df_pred['Timestamp'], cmap=CMAP_PREDICTED, s=SCATTER_SIZE, 
           label='Predicted', alpha=ALPHA_SCATTER, marker='^', edgecolors='black', linewidth=0.5)
ax4.plot(y_pred, z_pred, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax4.set_xlabel('Y Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax4.set_ylabel('Z Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax4.set_title('YZ Plane View', fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
ax4.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax4.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax4.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax4.axis('equal')
ax4.spines['top'].set_visible(False)
ax4.spines['right'].set_visible(False)

plt.tight_layout()
plt.savefig('ee_trajectory.png', dpi=300, bbox_inches='tight')

# Print trajectory statistics
print("\nEnd-Effector Trajectory Statistics:")
print("\nActual Trajectory (trimmed):")
print(f"X range: [{x_act.min():.4f}, {x_act.max():.4f}] m")
print(f"Y range: [{y_act.min():.4f}, {y_act.max():.4f}] m")
print(f"Z range: [{z_act.min():.4f}, {z_act.max():.4f}] m")
print(f"Total distance traveled: {np.sum(np.sqrt(np.diff(x_act)**2 + np.diff(y_act)**2 + np.diff(z_act)**2)):.4f} m")
print(f"Number of trajectory points: {len(df_act)}")

print("\nPredicted Trajectory:")
print(f"X range: [{x_pred.min():.4f}, {x_pred.max():.4f}] m")
print(f"Y range: [{y_pred.min():.4f}, {y_pred.max():.4f}] m")
print(f"Z range: [{z_pred.min():.4f}, {z_pred.max():.4f}] m")
print(f"Total distance traveled: {np.sum(np.sqrt(np.diff(x_pred)**2 + np.diff(y_pred)**2 + np.diff(z_pred)**2)):.4f} m")
print(f"Number of trajectory points: {len(df_pred)}")

# Create error plot
fig2 = plt.figure(figsize=(14, 6), facecolor=FIGURE_FACECOLOR)
fig2.suptitle('Trajectory Error Analysis', fontsize=TITLE_FONTSIZE+2, fontweight='bold', y=0.98)

# Error vs predicted trajectory point index
ax_err1 = fig2.add_subplot(121, facecolor=AXES_FACECOLOR)
point_indices = np.arange(1, len(position_error) + 1)
ax_err1.plot(point_indices, position_error, 'o-', color=COLOR_ERROR, linewidth=LINE_WIDTH, 
            markersize=10, markeredgecolor='black', markeredgewidth=0.5)
ax_err1.fill_between(point_indices, 0, position_error, alpha=0.3, color=COLOR_ERROR)
ax_err1.axhline(np.mean(position_error), color='red', linestyle='--', linewidth=2, 
               label=f'Mean: {np.mean(position_error):.4f} m', alpha=0.8)
ax_err1.set_xlabel('Predicted Trajectory Point Index', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax_err1.set_ylabel('EE Trajectory Error (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax_err1.set_title('Position Error vs Point Index', fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
ax_err1.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax_err1.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax_err1.set_xticks(point_indices)
ax_err1.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax_err1.spines['top'].set_visible(False)
ax_err1.spines['right'].set_visible(False)

# Error histogram
ax_err2 = fig2.add_subplot(122, facecolor=AXES_FACECOLOR)
n, bins, patches = ax_err2.hist(position_error, bins=20, color=COLOR_ERROR, alpha=0.7, 
                                edgecolor='black', linewidth=1.5)
# Color gradient for histogram bars
for i, patch in enumerate(patches):
    patch.set_facecolor(plt.cm.Greens(0.4 + 0.6 * i / len(patches)))
ax_err2.set_xlabel('EE Trajectory Error (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax_err2.set_ylabel('Frequency', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax_err2.set_title('Error Distribution', fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
ax_err2.axvline(np.mean(position_error), color='red', linestyle='--', linewidth=2.5, 
               label=f'Mean: {np.mean(position_error):.4f} m', alpha=0.8)
ax_err2.axvline(np.median(position_error), color='orange', linestyle='--', linewidth=2.5, 
               label=f'Median: {np.median(position_error):.4f} m', alpha=0.8)
ax_err2.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax_err2.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax_err2.grid(True, alpha=GRID_ALPHA, axis='y', linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax_err2.spines['top'].set_visible(False)
ax_err2.spines['right'].set_visible(False)

plt.tight_layout()
plt.savefig('ee_error_analysis.png', dpi=300, bbox_inches='tight')
plt.show()
