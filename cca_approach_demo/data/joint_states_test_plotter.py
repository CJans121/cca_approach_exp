##########################################################################
# Author: Crasun Jans
# Description: This script plots predicted joint states from CSV files.
# Usage: python task_data_plotter.py --planning_group <planning_group>
# Example: python task_data_plotter.py --planning_group mobile_body_and_arm
##########################################################################

import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import argparse
import os
import re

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
JOINT_LINE_WIDTH = 4.0 + LINEWIDTH_INCREMENT
ALPHA_SCATTER = 0.8
GRID_ALPHA = 0.25
GRID_LINESTYLE = '--'
GRID_LINEWIDTH = 0.5

# Figure styling
FIGURE_FACECOLOR = 'white'
AXES_FACECOLOR = '#f8f9fa'

# Parse command line arguments
parser = argparse.ArgumentParser(description='Plot Joint States from CSV files.')
parser.add_argument('--planning_group', type=str, default='', help='Specify the planning group to use (e.g., mobile_body_and_arm or arm)')
args = parser.parse_args()

if args.planning_group not in ['mobile_body_and_arm', 'arm']:
    print("Error: planning_group argument must be either 'mobile_body_and_arm' or 'arm'")
    exit(1)
planning_group = args.planning_group

# Get current directory name to figure out filename suffixes and fig title 
cwd_name = os.path.basename(os.getcwd())
cwd_name = re.sub(r'\d+$', '', cwd_name)
exp_name = cwd_name.replace('_', ' ').title()
FILENAME_PREFIX = exp_name.replace(' - ', ' ').replace(' ', '_').lower() + "_" + planning_group + "_"
FIG_TITLE_SUFFIX = " - " + exp_name

# Ad-hoc adjustment for door-closing whole-body control experiments
if cwd_name == 'door_closing_wbc':
    FIG_TITLE_SUFFIX = FIG_TITLE_SUFFIX[:-4]
    if planning_group == 'mobile_body_and_arm':
        FIG_TITLE_SUFFIX += " (Whole Body)"
    elif planning_group == 'arm':
        FIG_TITLE_SUFFIX += " (Arm Only)"

# Read the predicted trajectory CSV file
pred_file = [f for f in os.listdir('.') if f.startswith(f'pred_tf_and_joint_states_data_{planning_group}_robot_and_gripper_1770085230345466327') and f.endswith('.csv')][0]
df_pred = pd.read_csv(pred_file)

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

# Reconstruct timestamps from known time deltas
# if len(df_pred) > 1:
#     is_valve_turn = (cwd_name == 'valve_turn')
#     is_known_exp = cwd_name in ['door_closing_wbc', 'cabinet_opening', 'drawer_closing', 'drawer_opening']
#
#     if is_known_exp:
#         if planning_group == 'arm':
#             time_delta = 0.2
#         elif planning_group == 'mobile_body_and_arm':
#             time_delta = 0.3
#         else:
#             raise ValueError("Invalid planning group and predicted traj. time delta cannot be determined.")
#
#         pred_timestamps_sec = np.arange(len(df_pred)) * time_delta
#     elif is_valve_turn:
#         if planning_group == 'mobile_body_and_arm':
#             pred_timestamps_sec = np.arange(len(df_pred)) * 0.3
#         elif planning_group == 'arm':
#             num_points = len(df_pred)
#             pred_timestamps_sec = np.zeros(num_points)
#
#             first_segment_size = min(20, num_points)
#             pred_timestamps_sec[:first_segment_size] = np.arange(first_segment_size) * 0.1
#
#             if num_points > 20:
#                 last_time = pred_timestamps_sec[19]
#                 remaining_points = num_points - 20
#                 pred_timestamps_sec[20:] = last_time + (np.arange(1, remaining_points + 1) * 0.2)
#         else:
#             raise ValueError("Invalid planning group and predicted traj. time delta cannot be determined.")
#     else:
#         raise ValueError("Predicted trajectory time delta cannot be determined for this experiment directory.")
# else:
#     pred_timestamps_sec = np.array([0])
pred_timestamps_sec = (df_pred['Timestamp'].values)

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
fig = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax = fig.add_subplot(111, facecolor=AXES_FACECOLOR)

# Plot each joint
for joint, label, color in zip(joints_to_plot, labels_to_plot, colors_to_plot):
    joint_data = df_pred[joint].values
    
    # Unwrap body_or_vision to handle angle discontinuities
    if joint == 'body_or_vision':
        joint_data = np.unwrap(joint_data)
    
    ax.plot(pred_timestamps_sec, joint_data, '-', color=color, 
            linewidth=JOINT_LINE_WIDTH, label=label, alpha=ALPHA_SCATTER)

ax.set_xlabel('Time (s)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax.set_ylabel('Joint Value (rad)', fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.2, edgecolor='black', fancybox=True, ncol=2, loc='best')
ax.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax.spines['top'].set_visible(False)
ax.spines['right'].set_visible(False)

# Add minor gridlines
ax.minorticks_on()
ax.grid(True, which='minor', alpha=GRID_ALPHA*0.5, linestyle=':', linewidth=GRID_LINEWIDTH*0.7)

# Apply font weight to tick labels
for label in ax.get_xticklabels() + ax.get_yticklabels():
    label.set_fontweight(TICK_LABEL_FONTWEIGHT)

if ADD_TITLE:
    ax.set_title('Predicted Joint States' + FIG_TITLE_SUFFIX, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)

plt.tight_layout()
plt.savefig(f'{FILENAME_PREFIX}predicted_joint_states.png', dpi=300, bbox_inches='tight')
plt.show()
