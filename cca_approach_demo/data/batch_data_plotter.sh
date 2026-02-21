#!/bin/bash
# Author: Crasun Jans
# Description: This script automates the generation of task data plots for multiple experiments.
# It processes each experiment directory, runs the task_data_plotter.py script for specified planning groups,
# and saves the resulting plots in a centralized 'plots' directory.

# Array of all experiment directories
experiments=(
    "door_closing_wbc"
    "cabinet_opening"
    "drawer_closing"
    "drawer_opening"
    "valve_turn"
)

# Planning groups to process
planning_groups=("arm" "mobile_body_and_arm")

# "Dictionary" of trim settings per experiment
declare -A act_trim_start
declare -A act_trim_end

# Configure trims per experiment (edit here)
act_trim_start[door_closing_wbc]=0
act_trim_end[door_closing_wbc]=0

act_trim_start[cabinet_opening]=0
act_trim_end[cabinet_opening]=0

act_trim_start[drawer_closing]=0
act_trim_end[drawer_closing]=0

act_trim_start[drawer_opening]=0
act_trim_end[drawer_opening]=0

act_trim_start[valve_turn]=0
act_trim_end[valve_turn]=0

echo "Starting batch plotting for all experiments..."
echo "=============================================="

# Create plots directory if it doesn't exist
mkdir -p plots
echo "Created/verified plots directory"

# Loop through each experiment directory
for exp in "${experiments[@]}"; do
    # Get trim values for this experiment (default to 0 if not set)
    act_trim_start_val="${act_trim_start[$exp]:-0}"
    act_trim_end_val="${act_trim_end[$exp]:-0}"

    if [ -d "$exp" ]; then
        echo ""
        echo "Processing: $exp (trim_act_data=${act_trim_start_val} ${act_trim_end_val})"
        cd "$exp"
        
        # Try each planning group
        for pg in "${planning_groups[@]}"; do
            # Check if the required CSV files exist for this planning group
            act_file=$(ls act_tf_and_joint_states_data_${pg}_robot_and_gripper_*.csv 2>/dev/null | head -n 1)
            pred_file=$(ls pred_tf_and_joint_states_data_${pg}_robot_and_gripper_*.csv 2>/dev/null | head -n 1)
            
            if [ -n "$act_file" ] && [ -n "$pred_file" ]; then
                echo "  Running with planning_group: $pg"
                # Run without displaying plots (use matplotlib Agg backend)
                MPLBACKEND=Agg python3 ../task_data_plotter.py --planning_group "$pg" --trim_act_data "$act_trim_start_val" "$act_trim_end_val"
                
                if [ $? -eq 0 ]; then
                    # Move generated plots to the plots directory
                    mv ${exp}_${pg}_*.png ../plots/ 2>/dev/null
                    echo "  ✓ Successfully generated plots for $pg and moved to plots/"
                else
                    echo "  ✗ Error generating plots for $pg"
                fi
            fi
        done
        
        cd ..
    else
        echo "Warning: Directory $exp not found, skipping..."
    fi
done

echo ""
echo "=============================================="
echo "Batch plotting complete!"
echo "All plots have been saved in the 'plots' directory."
