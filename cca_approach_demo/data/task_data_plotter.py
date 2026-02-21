##########################################################################
# Author: Crasun Jans
# Description: This script reads actual and planned end-effector trajectory data for the specified planning group from CSV files,
# computes error metrics using an interpolated distance method, and generates various plots
# to visualize the trajectories and errors. It also plots joint states for the actual trajectory.
# Usage: python task_data_plotter.py --planning_group <planning_group>
# Example: python task_data_plotter.py --planning_group mobile_body_and_arm
# Note on generalizability of this script: 
#       There are two ad-hoc implements in this script for specific experiments to ensure correct functionality. In the future, remove them for generalization
#       and for plug-and-play use with other experiments.
#       1) Title suffix adjustment for door-closing whole-body control experiments (Marked as Ad-hoc block 1)
#       For general use, just remove this block.
#       2) Planned trajectory timestamp reconstruction based on known time deltas for specific experiments (Marked as Ad-hoc block 2)
#       For planned joint trajectory plot, timstamps are reconstructed based on known time deltas since the CSV files in these experiments 
#       only contain integer second timestamps (losing decimal precision). In the future this reconstruction may not be necessary
#       since the robot_state_recorder bug losing decimal precision is fixed as of 2026-01. To use the timestamps directly from the CSV files, 
#       replace the reconstructed timestamp codeblock with: planned_timestamps_sec = (df_planned['Timestamp'].values
# Note on actual data trimming:
#       Because, the actual data collection may last beyond planned trajectory execution and there can be irrelevant noise in data collection, the script automatically 
#       trims the actual trajectory to start and end at the points closest to the first and last points of the planned trajectory, respectively. 
#       This ensures a fair comparison between the two trajectories. Additionally, optionally, before this automatic trimming happens users can trimming lengths from the 
#       start and end of the actual trajectory using the --trim_act_data command line argument. This is useful if manual trimming is needed before automatic trimming.
#       In the future, during data collection, it is highly recommended to ensure correct timestamps in the planned and actual data files to facilitate point correspondence.
##########################################################################

import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
import argparse
import os
import re
 
# Whether to plot actual or planned joint states
JOINT_PLOT_TYPE = 'planned'  # Options: 'planned' or 'actual'
# Whether to add title suffix to plots
ADD_TITLE = True

# Font size constants
FONT_SIZE_INCREMENT = 4
TITLE_FONTSIZE = 16 + FONT_SIZE_INCREMENT
AXIS_LABEL_FONTSIZE = 13 + FONT_SIZE_INCREMENT
TICK_LABEL_FONTSIZE = 11 + FONT_SIZE_INCREMENT
LEGEND_FONTSIZE = 11 + FONT_SIZE_INCREMENT

# Font weight
TITLE_FONTWEIGHT = 'bold'
AXIS_LABEL_FONTWEIGHT = 'bold'
TICK_LABEL_FONTWEIGHT = 'bold'

# Plot styling constants
LINEWIDTH_INCREMENT = 2.0
SCATTER_SIZE_INCREMENT = 30
LINE_WIDTH = 2.5 + LINEWIDTH_INCREMENT  # Thickness for trajectory lines
JOINT_LINE_WIDTH = 4.0 + LINEWIDTH_INCREMENT  # Thickness for joint state curves
SCATTER_SIZE = 60 + SCATTER_SIZE_INCREMENT  # Size for scatter points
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
parser.add_argument('--trim_act_data', type=int, nargs=2, metavar=('ACT_START_TRIM_LENGTH', 'ACT_END_TRIM_LENGTH'), default=None, help='How many points to trim from the start and end of the actual data [act_start_trim_length, act_end_trim_length]. Example: --trim_act_data 10 2')
args = parser.parse_args()

# Validate args
# planning_group
if args.planning_group!='mobile_body_and_arm' and args.planning_group!='arm':
    # throw error and exit
    print("Error: planning_group argument must be either 'mobile_body_and_arm' or 'arm'")
    exit(1)
planning_group = args.planning_group

# trim_act_data
if args.trim_act_data is not None:
    if len(args.trim_act_data) != 2:
        raise ValueError(f"--trim_act_data expects 2 integers, got {len(args.trim_act_data)}")
    act_start_trim, act_end_trim = args.trim_act_data
    if act_start_trim < 0 or act_end_trim < 0:
        raise ValueError(f"Invalid --trim_act_data {args.trim_act_data}: values must be non-negative.")

# Get current directory name to figure out filename suffixes and fig title 
cwd_name = os.path.basename(os.getcwd())
cwd_name = re.sub(r'\d+$', '', cwd_name)   # remove trailing numbers
exp_name = cwd_name.replace('_', ' ').title()
FILENAME_PREFIX = exp_name.replace(' - ', ' ').replace(' ', '_').lower() + "_" + planning_group + "_"
FIG_TITLE_SUFFIX = " - " + exp_name

# For better readability for door-closing whole-body control experiments
# -----------------------------------------------
# Ad-hoc block 1
# -----------------------------------------------
if cwd_name == 'door_closing_wbc':
    FIG_TITLE_SUFFIX = FIG_TITLE_SUFFIX[:-4] # remove trailing ' Wbc'
    if planning_group == 'mobile_body_and_arm':
        FIG_TITLE_SUFFIX += " (Whole Body)"
    elif planning_group == 'arm':
        FIG_TITLE_SUFFIX += " (Arm Only)"
# -----------------------------------------------

# Read the CSV files
act_file = [f for f in os.listdir('.') if f.startswith(f'act_tf_and_joint_states_data_{planning_group}_robot_and_gripper_') and f.endswith('.csv')][0]
planned_file = [f for f in os.listdir('.') if f.startswith(f'pred_tf_and_joint_states_data_{planning_group}_robot_and_gripper_') and f.endswith('.csv')][0]
df_act = pd.read_csv(act_file)
df_planned = pd.read_csv(planned_file)

# ----------------------------------------------------
# Manual trimming of actual data by trim lengths
# ----------------------------------------------------
if args.trim_act_data is not None:
    act_start_trim, act_end_trim = args.trim_act_data
    n_act = len(df_act)

    if act_start_trim + act_end_trim >= n_act:
        raise ValueError(
            f"Invalid --trim_act_data {args.trim_act_data}: "
            f"start_trim + end_trim must be < number of actual samples ({n_act})."
        )

    start_idx = act_start_trim
    end_idx = n_act - act_end_trim  # slice end is exclusive

    print(f"\nTrimming actual trajectory by lengths: "
          f"start={act_start_trim}, end={act_end_trim} (total samples={n_act})")
    print(f"Keeping indices [{start_idx}, {end_idx - 1}] (0-based, inclusive)")
    df_act = df_act.iloc[start_idx:end_idx].reset_index(drop=True)

# Extract Planned EE position coordinates (do this first)
x_planned = df_planned['Pred EE x'].values
y_planned = df_planned['Pred EE y'].values
z_planned = df_planned['Pred EE z'].values

# Extract Actual EE position coordinates
x_act_full = df_act['Act EE x'].values
y_act_full = df_act['Act EE y'].values
z_act_full = df_act['Act EE z'].values

# Stack coordinates for distance calculations
L1_full = np.column_stack([x_act_full, y_act_full, z_act_full])  # Full actual trajectory
L2 = np.column_stack([x_planned, y_planned, z_planned])  # Planned trajectory

# Find the actual trajectory points corresponding to first and last planned points
first_planned_point = L2[0, :]
last_planned_point = L2[-1, :]

# Calculate distances from all actual points to first and last planned points
distances_to_first = np.sqrt(np.sum((L1_full - first_planned_point)**2, axis=1))
distances_to_last = np.sqrt(np.sum((L1_full - last_planned_point)**2, axis=1))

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

# Error plot
fig1 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax1 = fig1.add_subplot(221, facecolor=AXES_FACECOLOR)
point_indices = np.arange(1, len(position_error) + 1)
ax1.plot(point_indices, position_error, '-', color=COLOR_ERROR, linewidth=LINE_WIDTH, 
        alpha=ALPHA_LINE, zorder=2)
ax1.scatter(point_indices, position_error, c=COLOR_ERROR, s=SCATTER_SIZE, 
           alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5, zorder=3)
# ax1.fill_between(point_indices, 0, position_error, alpha=0.3, color=COLOR_ERROR)
ax1.set_xlabel('Planned Trajectory Point Index', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.set_ylabel('EE Trajectory Error (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax1.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
# Downsample x-ticks if too many points
if len(point_indices) > 10:
    ax1.set_xticks(np.arange(5, len(point_indices) + 1, 5))
else:
    ax1.set_xticks(point_indices)
ax1.spines['top'].set_visible(False)
ax1.spines['right'].set_visible(False)

# Apply font weight to all tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for label in ax.get_xticklabels() + ax.get_yticklabels():
            label.set_fontweight(TICK_LABEL_FONTWEIGHT)

if ADD_TITLE:
    ax1.set_title('Position Error' + FIG_TITLE_SUFFIX, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)

# Save plot
plt.tight_layout()
plt.savefig(f'{FILENAME_PREFIX}ee_trajectory_error.png', dpi=300, bbox_inches='tight')

# XY plane view
fig2 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax2 = fig2.add_subplot(221, facecolor=AXES_FACECOLOR)
ax2.scatter(x_act, y_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, s=SCATTER_SIZE, 
           label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax2.plot(x_act, y_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax2.scatter(x_planned, y_planned, c=df_planned['Timestamp'], cmap=CMAP_PREDICTED, s=SCATTER_SIZE, 
           label='Planned', alpha=ALPHA_SCATTER, marker='^', edgecolors='black', linewidth=0.5)
ax2.plot(x_planned, y_planned, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax2.set_xlabel('X Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax2.set_ylabel('Y Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax2.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax2.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax2.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax2.axis('equal')
ax2.spines['top'].set_visible(False)
ax2.spines['right'].set_visible(False)

# Apply font weight to all tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for label in ax.get_xticklabels() + ax.get_yticklabels():
            label.set_fontweight(TICK_LABEL_FONTWEIGHT)

if ADD_TITLE:
    ax2.set_title('XY Plane View' + FIG_TITLE_SUFFIX, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)

# Save plot
plt.tight_layout()
plt.savefig(f'{FILENAME_PREFIX}ee_trajectory_xy.png', dpi=300, bbox_inches='tight')

# XZ plane view
fig3 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax3 = fig3.add_subplot(221, facecolor=AXES_FACECOLOR)
ax3.scatter(x_act, z_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, s=SCATTER_SIZE, 
           label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax3.plot(x_act, z_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax3.scatter(x_planned, z_planned, c=df_planned['Timestamp'], cmap=CMAP_PREDICTED, s=SCATTER_SIZE, 
           label='Planned', alpha=ALPHA_SCATTER, marker='^', edgecolors='black', linewidth=0.5)
ax3.plot(x_planned, z_planned, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax3.set_xlabel('X Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax3.set_ylabel('Z Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax3.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax3.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax3.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax3.axis('equal')
ax3.spines['top'].set_visible(False)
ax3.spines['right'].set_visible(False)

# Apply font weight to all tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for label in ax.get_xticklabels() + ax.get_yticklabels():
            label.set_fontweight(TICK_LABEL_FONTWEIGHT)

if ADD_TITLE:
    ax3.set_title('XZ Plane View' + FIG_TITLE_SUFFIX, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)

# Save plot
plt.tight_layout()
plt.savefig(f'{FILENAME_PREFIX}ee_trajectory_xz.png', dpi=300, bbox_inches='tight')

# YZ plane view
fig4 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax4 = fig4.add_subplot(221, facecolor=AXES_FACECOLOR)
ax4.scatter(y_act, z_act, c=df_act['Timestamp'].values, cmap=CMAP_ACTUAL, s=SCATTER_SIZE, 
           label='Actual', alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5)
ax4.plot(y_act, z_act, color=COLOR_ACTUAL, alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax4.scatter(y_planned, z_planned, c=df_planned['Timestamp'], cmap=CMAP_PREDICTED, s=SCATTER_SIZE, 
           label='Planned', alpha=ALPHA_SCATTER, marker='^', edgecolors='black', linewidth=0.5)
ax4.plot(y_planned, z_planned, color=COLOR_PREDICTED, linestyle='--', alpha=ALPHA_LINE, linewidth=LINE_WIDTH)
ax4.set_xlabel('Y Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax4.set_ylabel('Z Position (m)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax4.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')
ax4.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax4.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax4.axis('equal')
ax4.spines['top'].set_visible(False)
ax4.spines['right'].set_visible(False)

# Apply font weight to all tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for label in ax.get_xticklabels() + ax.get_yticklabels():
            label.set_fontweight(TICK_LABEL_FONTWEIGHT)

if ADD_TITLE:
    ax4.set_title('YZ Plane View' + FIG_TITLE_SUFFIX, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)

# Save plot
plt.tight_layout()
plt.savefig(f'{FILENAME_PREFIX}ee_trajectory_yz.png', dpi=300, bbox_inches='tight')

# Print trajectory statistics
print("\nEnd-Effector Trajectory Statistics:")
print("\nActual Trajectory (trimmed):")
print(f"X range: [{x_act.min():.4f}, {x_act.max():.4f}] m")
print(f"Y range: [{y_act.min():.4f}, {y_act.max():.4f}] m")
print(f"Z range: [{z_act.min():.4f}, {z_act.max():.4f}] m")
print(f"Total distance traveled: {np.sum(np.sqrt(np.diff(x_act)**2 + np.diff(y_act)**2 + np.diff(z_act)**2)):.4f} m")
print(f"Number of trajectory points: {len(df_act)}")

print("\nPlanned Trajectory:")
print(f"X range: [{x_planned.min():.4f}, {x_planned.max():.4f}] m")
print(f"Y range: [{y_planned.min():.4f}, {y_planned.max():.4f}] m")
print(f"Z range: [{z_planned.min():.4f}, {z_planned.max():.4f}] m")
print(f"Total distance traveled: {np.sum(np.sqrt(np.diff(x_planned)**2 + np.diff(y_planned)**2 + np.diff(z_planned)**2)):.4f} m")
print(f"Number of trajectory points: {len(df_planned)}")

# Plot joint states from actual trajectory (trimmed)
# Define joint state columns based on planning group
body_joints = ['body_x_vision', 'body_y_vision', 'body_or_vision']
arm_joints = ['arm0_shoulder_yaw', 'arm0_shoulder_pitch', 'arm0_elbow_pitch', 
              'arm0_elbow_roll', 'arm0_wrist_pitch', 'arm0_wrist_roll']

# Joint labels for cleaner display
body_labels = ['Body X', 'Body Y', 'Body Orientation']
arm_labels = ['Shoulder Yaw', 'Shoulder Pitch', 'Elbow Pitch', 
              'Elbow Roll', 'Wrist Pitch', 'Wrist Roll']

# Color palette for different joints
body_colors = ['#1f77b4', '#ff7f0e', '#2ca02c']
arm_colors = ['#d62728', '#9467bd', '#8c564b', '#e377c2', '#7f7f7f', '#bcbd22']

# Convert timestamps to seconds (relative to first timestamp)
act_timestamps_ns = df_act['Timestamp'].values
act_timestamps_sec = (act_timestamps_ns - act_timestamps_ns[0]) / 1e9  # Convert nanoseconds to seconds

# For planned trajectory - reconstruct timestamps from known time deltas -- time deltas gotten from Github history
# The timestamps in the CSV only have integer seconds (lost decimal precision)
# -----------------------------------------------
# Ad-hoc block 2
# -----------------------------------------------
if len(df_planned) > 1:
    # Determine time delta based on directory name and planning group
    is_valve_turn = (cwd_name == 'valve_turn')
    is_known_exp = cwd_name in ['door_closing_wbc', 'cabinet_opening', 'drawer_closing', 'drawer_opening']
    
    if is_known_exp:
        if planning_group == 'arm':
            time_delta = 0.2
        elif planning_group == 'mobile_body_and_arm':
            time_delta = 0.3
        else:
            raise ValueError("Invalid planning group and planned traj. time delta cannot be determined.")
        
        # Create timestamps: 0, time_delta, 2*time_delta, ...
        planned_timestamps_sec = np.arange(len(df_planned)) * time_delta
    elif is_valve_turn:
        # For valve_turn directories
        if planning_group == 'mobile_body_and_arm':
            # Constant 0.3 time delta for all points
            planned_timestamps_sec = np.arange(len(df_planned)) * 0.3
        elif planning_group == 'arm':
            # First 20 points: 0.1 time delta, remaining points: 0.2 time delta
            num_points = len(df_planned)
            planned_timestamps_sec = np.zeros(num_points)
            
            # First 20 points (or all if fewer than 20): 0, 0.1, 0.2, ..., 1.9
            first_segment_size = min(20, num_points)
            planned_timestamps_sec[:first_segment_size] = np.arange(first_segment_size) * 0.1
            
            # Remaining points continue from last timestamp with 0.2 delta
            if num_points > 20:
                last_time = planned_timestamps_sec[19]  # Time at 20th point (index 19)
                remaining_points = num_points - 20
                planned_timestamps_sec[20:] = last_time + (np.arange(1, remaining_points + 1) * 0.2)
        else:
            raise ValueError("Invalid planning group and planned traj. time delta cannot be determined.")
    else:
        raise ValueError("Planned trajectory time delta cannot be determined for this experiment directory.")
else:
    planned_timestamps_sec = np.array([0])
#-----------------------------------------------

# Determine which joints to plot based on planning group
if planning_group == 'mobile_body_and_arm':
    joints_to_plot = body_joints + arm_joints
    labels_to_plot = body_labels + arm_labels
    colors_to_plot = body_colors + arm_colors
else:  # planning_group == 'arm'
    joints_to_plot = arm_joints
    labels_to_plot = arm_labels
    colors_to_plot = arm_colors

# Joint states plot
fig5 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax5 = fig5.add_subplot(221, facecolor=AXES_FACECOLOR)

# Plot each joint
if JOINT_PLOT_TYPE == 'planned':
    timestamps_sec = planned_timestamps_sec
    df_to_use = df_planned
elif JOINT_PLOT_TYPE == 'actual':
    timestamps_sec = act_timestamps_sec
    df_to_use = df_act
else:
    raise ValueError("JOINT_PLOT_TYPE must be either 'planned' or 'actual'")

for joint, label, color in zip(joints_to_plot, labels_to_plot, colors_to_plot):
    joint_data = df_to_use[joint].values
    
    # Unwrap body_or_vision to handle angle discontinuities
    if joint == 'body_or_vision':
        joint_data = np.unwrap(joint_data)
    
    ax5.plot(timestamps_sec, joint_data, '-', color=color, 
                  linewidth=JOINT_LINE_WIDTH, label=label, alpha=ALPHA_SCATTER)

ax5.set_xlabel('Time (s)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax5.set_ylabel('Joint Value (rad)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)

ax5.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.2, edgecolor='black', fancybox=True, ncol=2, loc='best')

ax5.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax5.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax5.spines['top'].set_visible(False)
ax5.spines['right'].set_visible(False)

# Add minor gridlines for better readability
ax5.minorticks_on()
ax5.grid(True, which='minor', alpha=GRID_ALPHA*0.5, linestyle=':', linewidth=GRID_LINEWIDTH*0.7)

# Apply font weight to all tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for label in ax.get_xticklabels() + ax.get_yticklabels():
            label.set_fontweight(TICK_LABEL_FONTWEIGHT)

if ADD_TITLE:
    ax5.set_title('Joint States' + FIG_TITLE_SUFFIX, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)

plt.tight_layout()
plt.savefig(f'{FILENAME_PREFIX}joint_states.png', dpi=300, bbox_inches='tight')

plt.show()
