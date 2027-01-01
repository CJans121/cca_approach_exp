"""Loading and statistics shared by the scripts that evaluate the cca_approach_exp CSVs."""
import glob
import math
import os

import pandas as pd

ROBOTS = {'spot': 'Spot Arm (6-DoF)', 'kinova': 'Kinova Gen3 (7-DoF)'}
ROBOT_COLORS = {'spot': '#1f77b4', 'kinova': '#ff7f0e'}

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


def find_files(data_dir, experiment):
    """Detailed CSVs of an experiment as (path, robot, start)."""
    files = []
    for robot in ROBOTS:
        prefix = f'planner_metrics_{experiment}_{robot}_'
        for path in sorted(glob.glob(os.path.join(data_dir, prefix + '*.csv'))):
            files.append((path, robot, os.path.basename(path)[len(prefix):-len('.csv')]))
    return files


def finish(df):
    """Common clean-up: names, milliseconds, and no metrics for failed queries (the node writes placeholders)."""
    df = df.rename(columns=METRICS)
    df['success'] = df['success'].astype(float) == 1.0
    df['time_ms'] = 1000.0 * df['time_ms']
    df.loc[~df['success'], list(METRICS.values())] = float('nan')
    df['query'] = df['start'] + '/' + df['query'].astype(str)
    return df


def load_pose_goals(data_dir, experiment):
    """Loads 'pose_goal' or 'gamma' CSVs, which have one row per goal, into one row per goal and planner."""
    parts = []
    for path, robot, start in find_files(data_dir, experiment):
        wide = pd.read_csv(path, skiprows=1, dtype=str)  # The first line has the start configuration
        wide = wide[wide['pose_index'].str.fullmatch(r'\d+')]  # Drop the row with the aggregates
        suffix = '_partial_success'
        for planner in [c[:-len(suffix)] for c in wide.columns if c.endswith(suffix)]:
            part = pd.DataFrame({m: wide[f'{planner}_{m}'].astype(float) for m in METRICS})
            part['success'] = wide[f'{planner}_success'].astype(float)
            invalid = wide[f'{planner}_validation_failure'].astype(float) == 1.0
            part['failure'] = ['none' if s == 1.0 else 'invalid_path' if i else 'no_path'
                               for s, i in zip(part['success'], invalid)]
            parts.append(part.assign(robot=robot, start=start, query=wide['pose_index'], planner=planner))
    return finish(pd.concat(parts, ignore_index=True)) if parts else None


def load_full_sequence(data_dir):
    """Loads 'full_sequence' CSVs, one row per task, method, approach planner and phase."""
    parts = [pd.read_csv(path, keep_default_na=False, na_values=['']).assign(robot=robot, start=start)
             for path, robot, start in find_files(data_dir, 'full_sequence')]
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
