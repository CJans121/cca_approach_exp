import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
import argparse
import os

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

# Extract Actual EE position coordinates and convert to numpy arrays
x_act = df_act['Act EE x'].values
y_act = df_act['Act EE y'].values
z_act = df_act['Act EE z'].values

# Extract Predicted EE position coordinates and convert to numpy arrays
x_pred = df_pred['Pred EE x'].values
y_pred = df_pred['Pred EE y'].values
z_pred = df_pred['Pred EE z'].values

# Create a 3D plot
fig = plt.figure(figsize=(12, 10))

# 3D trajectory plot
ax1 = fig.add_subplot(221, projection='3d')
# Plot actual trajectory
scatter_act = ax1.scatter(x_act, y_act, z_act, c=df_act['Timestamp'], cmap='viridis', s=50, label='Actual', alpha=0.7)
ax1.plot(x_act, y_act, z_act, 'b-', alpha=0.5, linewidth=2, label='Actual')
# Plot predicted trajectory
scatter_pred = ax1.scatter(x_pred, y_pred, z_pred, c=df_pred['Timestamp'], cmap='plasma', s=50, label='Predicted', alpha=0.7, marker='^')
ax1.plot(x_pred, y_pred, z_pred, 'r--', alpha=0.5, linewidth=2, label='Predicted')
ax1.set_xlabel('X Position (m)')
ax1.set_ylabel('Y Position (m)')
ax1.set_zlabel('Z Position (m)')
ax1.set_title('3D End-Effector Trajectory')
ax1.legend()
plt.colorbar(scatter_act, ax=ax1, label='Timestamp')

# XY plane view
ax2 = fig.add_subplot(222)
ax2.scatter(x_act, y_act, c=df_act['Timestamp'], cmap='viridis', s=50, label='Actual', alpha=0.7)
ax2.plot(x_act, y_act, 'b-', alpha=0.5, linewidth=2)
ax2.scatter(x_pred, y_pred, c=df_pred['Timestamp'], cmap='plasma', s=50, label='Predicted', alpha=0.7, marker='^')
ax2.plot(x_pred, y_pred, 'r--', alpha=0.5, linewidth=2)
ax2.set_xlabel('X Position (m)')
ax2.set_ylabel('Y Position (m)')
ax2.set_title('XY Plane View')
ax2.legend()
ax2.grid(True, alpha=0.3)
ax2.axis('equal')

# XZ plane view
ax3 = fig.add_subplot(223)
ax3.scatter(x_act, z_act, c=df_act['Timestamp'], cmap='viridis', s=50, label='Actual', alpha=0.7)
ax3.plot(x_act, z_act, 'b-', alpha=0.5, linewidth=2)
ax3.scatter(x_pred, z_pred, c=df_pred['Timestamp'], cmap='plasma', s=50, label='Predicted', alpha=0.7, marker='^')
ax3.plot(x_pred, z_pred, 'r--', alpha=0.5, linewidth=2)
ax3.set_xlabel('X Position (m)')
ax3.set_ylabel('Z Position (m)')
ax3.set_title('XZ Plane View')
ax3.legend()
ax3.grid(True, alpha=0.3)
ax3.axis('equal')

# YZ plane view
ax4 = fig.add_subplot(224)
ax4.scatter(y_act, z_act, c=df_act['Timestamp'], cmap='viridis', s=50, label='Actual', alpha=0.7)
ax4.plot(y_act, z_act, 'b-', alpha=0.5, linewidth=2)
ax4.scatter(y_pred, z_pred, c=df_pred['Timestamp'], cmap='plasma', s=50, label='Predicted', alpha=0.7, marker='^')
ax4.plot(y_pred, z_pred, 'r--', alpha=0.5, linewidth=2)
ax4.set_xlabel('Y Position (m)')
ax4.set_ylabel('Z Position (m)')
ax4.set_title('YZ Plane View')
ax4.legend()
ax4.grid(True, alpha=0.3)
ax4.axis('equal')

plt.tight_layout()
plt.savefig('ee_trajectory.png', dpi=300, bbox_inches='tight')

# Print trajectory statistics
print("End-Effector Trajectory Statistics:")
print("\nActual Trajectory:")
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

# Calculate error metrics and create error plots
if len(x_act) == len(x_pred):
    position_error = np.sqrt((x_act - x_pred)**2 + (y_act - y_pred)**2 + (z_act - z_pred)**2)
    print("\nError Metrics:")
    print(f"Mean position error: {np.mean(position_error):.4f} m")
    print(f"Max position error: {np.max(position_error):.4f} m")
    print(f"RMS position error: {np.sqrt(np.mean(position_error**2)):.4f} m")
    
    # Create error plot
    fig2 = plt.figure(figsize=(12, 5))
    
    # Error vs iteration number
    ax_err1 = fig2.add_subplot(121)
    ax_err1.plot(range(len(position_error)), position_error, 'g-', linewidth=2, marker='o', markersize=4)
    ax_err1.set_xlabel('Iteration Number')
    ax_err1.set_ylabel('Euclidean Distance Error (m)')
    ax_err1.set_title('Position Error vs Iteration')
    ax_err1.grid(True, alpha=0.3)
    
    # Error histogram
    ax_err2 = fig2.add_subplot(122)
    ax_err2.hist(position_error, bins=20, color='green', alpha=0.7, edgecolor='black')
    ax_err2.set_xlabel('Euclidean Distance Error (m)')
    ax_err2.set_ylabel('Frequency')
    ax_err2.set_title('Error Distribution')
    ax_err2.axvline(np.mean(position_error), color='red', linestyle='--', linewidth=2, label=f'Mean: {np.mean(position_error):.4f} m')
    ax_err2.legend()
    ax_err2.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig('ee_error_analysis.png', dpi=300, bbox_inches='tight')
    
    # Show all figures at once
    plt.show()
else:
    print(f"\nWarning: Actual and predicted trajectories have different lengths ({len(x_act)} vs {len(x_pred)})")
    print("Computing error using interpolated distance method (matching MATLAB approach)...")
    
    # Stack coordinates into Nx3 arrays
    L1 = np.column_stack([x_act, y_act, z_act])  # Actual trajectory
    L2 = np.column_stack([x_pred, y_pred, z_pred])  # Predicted trajectory
    
    # For each point in L2 (predicted), find distance to closest point on L1 (actual) trajectory
    distances = np.zeros(len(L2))
    
    for i in range(len(L2)):
        point_to_find = L2[i, :]
        
        # Calculate Euclidean distances to all points in L1
        distances_to_L1 = np.sqrt(np.sum((L1 - point_to_find)**2, axis=1))
        
        # Find the two closest points in L1
        min_indices = np.argpartition(distances_to_L1, 2)[:2]
        closest_points = L1[min_indices, :]
        
        # Interpolate between the two closest points
        t = np.linspace(0, 1, 100)
        interpolated_points = closest_points[0] + np.outer(t, (closest_points[1] - closest_points[0]))
        
        # Calculate distances to all interpolated points
        distances_to_interpolated = np.sqrt(np.sum((interpolated_points - point_to_find)**2, axis=1))
        
        # Store the minimum distance
        distances[i] = np.min(distances_to_interpolated)
    
    position_error = distances
    
    print("\nError Metrics (using interpolated distance method):")
    print(f"Mean position error: {np.mean(position_error):.4f} m")
    print(f"Max position error: {np.max(position_error):.4f} m")
    print(f"Min position error: {np.min(position_error):.4f} m")
    print(f"RMS position error: {np.sqrt(np.mean(position_error**2)):.4f} m")
    
    # Create error plot
    fig2 = plt.figure(figsize=(12, 5))
    
    # Error vs predicted trajectory point index
    ax_err1 = fig2.add_subplot(121)
    point_indices = np.arange(1, len(position_error) + 1)
    ax_err1.plot(point_indices, position_error, 'o-', color='#A2142F', linewidth=2, markersize=8)
    ax_err1.set_xlabel('Predicted Trajectory Point Index')
    ax_err1.set_ylabel('EE Trajectory Error (m)')
    ax_err1.set_title('Position Error vs Predicted Point Index')
    ax_err1.grid(True, alpha=0.3)
    ax_err1.set_xticks(point_indices)
    
    # Error histogram
    ax_err2 = fig2.add_subplot(122)
    ax_err2.hist(position_error, bins=20, color='green', alpha=0.7, edgecolor='black')
    ax_err2.set_xlabel('EE Trajectory Error (m)')
    ax_err2.set_ylabel('Frequency')
    ax_err2.set_title('Error Distribution')
    ax_err2.axvline(np.mean(position_error), color='red', linestyle='--', linewidth=2, label=f'Mean: {np.mean(position_error):.4f} m')
    ax_err2.legend()
    ax_err2.grid(True, alpha=0.3, axis='y')
    
    plt.tight_layout()
    plt.savefig('ee_error_analysis.png', dpi=300, bbox_inches='tight')
    plt.show()
