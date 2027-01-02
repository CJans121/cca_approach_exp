"""Loading and statistics shared by the scripts that evaluate the cca_approach_exp CSVs."""
import argparse
import math
import os

import numpy as np
import pandas as pd

# Robots to evaluate, by the name in the file names. parse_args keeps only the selected ones.
ROBOTS = {'spot': 'Spot Arm (6-DoF)', 'kinova': 'Kinova Gen3 (7-DoF)', 'spot_body_arm': 'Spot Body and Arm (9-DoF)'}
ROBOT_COLORS = {'spot': '#1f77b4', 'kinova': '#ff7f0e', 'spot_body_arm': '#7b3fa0'}
ROBOT_OPTIONS = {'spot_arm': 'spot', 'kinova': 'kinova', 'spot_body_arm': 'spot_body_arm'}  # --robots -> name in the file names
MOBILE_ROBOTS = ['spot_body_arm']  # Their joint distance is the one of the arm. The body is measured separately.

# CSV column -> name used in the scripts
METRICS = {
    'planning_time': 'time_ms',
    'trajectory_point_count': 'waypoints',
    'joint_length': 'joint_dist',
    'cartesian_length_pos': 'ee_pos_dist',
    'cartesian_length_or': 'ee_rot_dist',
    'final_position_error': 'pos_error',
    'final_orientation_error': 'rot_error',
}
# Length of the body's path on the ground (m) and its rotation along the path (rad), only for MOBILE_ROBOTS
BODY_METRICS = {'body_translation': 'body_pos_dist', 'body_rotation': 'body_rot_dist'}
OPTIONAL_COLUMNS = [*BODY_METRICS, 'elapsed_time']  # Not in the CSVs of pose goals from before these were added


# Recorded for every complete path, also if it is rejected. CSV column -> name used in the scripts
PATH_COLUMNS = {
    'max_joint_step': 'max_joint_step',  # Largest change of one joint between two raw waypoints (rad)
    'valid_without_jump_rule': 'valid_without_jump_rule',  # Passes everything except possibly the joint jump rule
    'raw_point_count': 'raw_points',
    'waypoint_check_time': 'check_ms',
}
FAILURES = ['no_path', 'waypoint_check', 'joint_jump', 'invalid_path', 'not_attempted', 'no_candidate']
MAX_JOINT_STEP = 1.0  # As in cca_approach_exp_node.cpp


def parse_args(description):
    """Data directory, output directory and robots from the command line. Removes the other robots from ROBOTS."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('data_dir', nargs='?', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'revision'))
    parser.add_argument('output_dir', nargs='?', help='default: analysis/ in the data directory')
    parser.add_argument('--robots', nargs='+', choices=list(ROBOT_OPTIONS), default=list(ROBOT_OPTIONS),
                        help='robots in the tables and figures, default: all')
    args = parser.parse_intermixed_args()
    for robot in set(ROBOTS) - {ROBOT_OPTIONS[r] for r in args.robots}:
        del ROBOTS[robot]
    return args.data_dir, args.output_dir or os.path.join(args.data_dir, 'analysis'), args.robots


def find_files(data_dir, experiment):
    """Detailed CSVs of an experiment as (path, robot)."""
    files = [(os.path.join(data_dir, f'planner_metrics_{experiment}_{robot}.csv'), robot) for robot in ROBOTS]
    return [f for f in files if os.path.exists(f[0])]


def finish(df):
    """Common clean-up: names, milliseconds, and no metrics for failed queries (the node writes placeholders)."""
    df = df.rename(columns={**METRICS, **PATH_COLUMNS, **BODY_METRICS})
    df['valid_without_jump_rule'] = df['valid_without_jump_rule'].astype(float) == 1.0
    df['check_ms'] = 1000.0 * df['check_ms']
    df['success'] = df['success'].astype(float) == 1.0
    df['time_ms'] = 1000.0 * df['time_ms']
    if 'elapsed_time' in df:
        df['elapsed_ms'] = 1000.0 * df['elapsed_time']  # Also for failures
    for column in BODY_METRICS.values():
        df[column] = (df[column] if column in df else pd.Series(index=df.index, dtype=float)).where(df['robot'].isin(MOBILE_ROBOTS))
    df.loc[~df['success'], [*METRICS.values(), *BODY_METRICS.values()]] = float('nan')
    df['query'] = df['query'].astype(int)  # Index in the query file
    return df


def load_pose_goals(data_dir, experiment):
    """Loads 'pose_goal' or 'gamma' CSVs, which have one row per goal, into one row per goal and planner."""
    parts = []
    for path, robot in find_files(data_dir, experiment):
        wide = pd.read_csv(path, dtype=str)
        wide = wide[wide['pose_index'].str.fullmatch(r'\d+')]  # Drop the row with the aggregates
        suffix = '_partial_success'
        for planner in [c[:-len(suffix)] for c in wide.columns if c.endswith(suffix)]:
            part = pd.DataFrame({m: wide[f'{planner}_{m}'].astype(float) for m in [*METRICS, *PATH_COLUMNS, 'raw_median_ee_step']})
            for m in OPTIONAL_COLUMNS:
                part[m] = wide[f'{planner}_{m}'].astype(float) if f'{planner}_{m}' in wide else np.nan
            part['success'] = wide[f'{planner}_success'].astype(float)
            part['failure'] = wide[f'{planner}_failure']
            no_path = part['raw_point_count'] == 0
            part.loc[no_path, ['max_joint_step', 'raw_point_count', 'raw_median_ee_step']] = np.nan
            parts.append(part.assign(robot=robot, query=wide['pose_index'], planner=planner))
    return finish(pd.concat(parts, ignore_index=True)) if parts else None


def load_full_sequence(data_dir):
    """Loads 'full_sequence' CSVs, one row per task, method, approach planner and phase."""
    parts = [pd.read_csv(path, keep_default_na=False, na_values=['']).assign(robot=robot)
             for path, robot in find_files(data_dir, 'full_sequence')]
    return finish(pd.concat(parts, ignore_index=True).rename(columns={'task': 'query'})) if parts else None


def wilson(successes, n, z=1.959964):
    """95% Wilson score interval of a success rate."""
    if n == 0:
        return float('nan'), float('nan')
    p = successes / n
    center = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    # Exactly 0 and 1 at the ends, where rounding would put the rate outside of the interval
    return 0.0 if successes == 0 else center - half, 1.0 if successes == n else center + half


def quartiles(values):
    """Median, 25th and 75th percentile; NaN if there are no values."""
    values = pd.Series(values, dtype=float).dropna()
    return values.median(), values.quantile(0.25), values.quantile(0.75)


def solved_by_all(df, key):
    """Queries that every method (every value of the column key) solved. Queries must be unique within df."""
    solved = df.pivot(index='query', columns=key, values='success')
    return solved.index[(solved == True).all(axis=1)]  # noqa: E712, a missing result counts as not solved


def jump_rule_applies(planner, phase=None):
    """OMPL's own paths are exempt. In full sequences, the steps of the phase 'full' leave them out already."""
    exempt = planner.replace('kConfigDefault', '') in ('RRT', 'RRTstar', 'RRTConnect', 'PRM', 'PRMstar')
    return not exempt or phase in ('post_grasp', 'full')


def successes_at(df, threshold):
    """Successes if the joint jump rule had this threshold, from the recorded steps. df: one planner (and phase)."""
    return df['valid_without_jump_rule'] & (df['max_joint_step'] <= threshold)


def save_figure(fig, path):
    """Without the date in PDFs, so that the same data gives the same file"""
    fig.savefig(path, dpi=300, bbox_inches='tight', metadata={'CreationDate': None} if path.endswith('.pdf') else None)
