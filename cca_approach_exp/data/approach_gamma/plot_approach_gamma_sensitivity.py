##########################################################################
# Description: This script reads the gamma study CSVs of cca_approach_exp for
# two robot platforms (Spot Arm 6-DoF and Kinova Gen3 7-DoF) and both IK
# solvers (LC-IK and projection), and plots success rate and planning time as
# a function of gamma on a log-scale x-axis. Plot style matches the existing
# task_data_plotter.py style.
#   Success rate:  over all goals, with 95% Wilson intervals
#   Planning time: median and IQR over the goals solved by every variant
#                  (solver and gamma) with a success rate of at least
#                  MIN_SUCCESS_RATE; the other variants, which mostly run out
#                  of iterations, are drawn at the top as "Max Iterations
#                  Reached"
# Also writes approach_gamma_summary.csv with the distances.
# Usage: python plot_approach_gamma_sensitivity.py [data dir] [output dir]
# Input files: planner_metrics_gamma_<robot>_<start>.csv, by default in
# ../revision; the output goes to <data dir>/analysis. The older CSVs next to this script have a different protocol;
# the version of this script that plots them is in the git history.
##########################################################################

import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
import pandas as pd

script_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(script_dir))
from experiment_data import ROBOTS, ROBOT_COLORS, load_pose_goals, quartiles, solved_by_all, wilson  # noqa: E402

# -----------------------------------------------------------------------
# Plot styling constants (matched to task_data_plotter.py)
# -----------------------------------------------------------------------
FONT_SIZE_INCREMENT = 4
TITLE_FONTSIZE      = 16 + FONT_SIZE_INCREMENT
AXIS_LABEL_FONTSIZE = 13 + FONT_SIZE_INCREMENT
TICK_LABEL_FONTSIZE = 11 + FONT_SIZE_INCREMENT
LEGEND_FONTSIZE     = 11 + FONT_SIZE_INCREMENT

TITLE_FONTWEIGHT      = 'bold'
AXIS_LABEL_FONTWEIGHT = 'bold'
TICK_LABEL_FONTWEIGHT = 'bold'

LINEWIDTH_INCREMENT = 2.0
SCATTER_SIZE_INCREMENT = 30
LINE_WIDTH    = 2.5 + LINEWIDTH_INCREMENT
SCATTER_SIZE  = 60  + SCATTER_SIZE_INCREMENT
ALPHA_SCATTER = 0.8
ALPHA_LINE    = 0.6
GRID_ALPHA      = 0.25
GRID_LINESTYLE  = '--'
GRID_LINEWIDTH  = 0.5

FIGURE_FACECOLOR = 'white'
AXES_FACECOLOR   = '#f8f9fa'

ADD_TITLE = True

MIN_SUCCESS_RATE = 0.5
# Solver -> line style, face of the markers, horizontal shift (factor) so that overlapping markers stay visible
SOLVERS = {'LC-IK': ('-', True, 0.88), 'Projection': ('--', False, 1.14)}

# -----------------------------------------------------------------------
# Load and summarize data
# -----------------------------------------------------------------------
data_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(script_dir, '..', 'revision')
output_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(data_dir, 'analysis')
os.makedirs(output_dir, exist_ok=True)

df = load_pose_goals(data_dir, 'gamma')
if df is None:
    raise ValueError(f'No planner_metrics_gamma_<robot>_<start>.csv files in {data_dir}')

# Planner names are e.g. CCA_ROT_g0.001000 and CCA_ROT_PROJ_g0.001000
df['gamma'] = df['planner'].str.extract(r'_g([0-9.]+)$')[0].astype(float)
df['solver'] = np.where(df['planner'].str.contains('_PROJ_'), 'Projection', 'LC-IK')

rows = []
for robot, d in df.groupby('robot', sort=False):
    rates = d.groupby('planner')['success'].mean()
    compared = rates.index[rates >= MIN_SUCCESS_RATE]
    common = solved_by_all(d[d['planner'].isin(compared)], 'planner')
    print(f'{ROBOTS[robot]}: {d["query"].nunique()} goals, {len(common)} solved by all {len(compared)} variants with '
          f'at least {100 * MIN_SUCCESS_RATE:.0f}% success')
    for (solver, gamma), g in d.groupby(['solver', 'gamma']):
        n, k = len(g), int(g['success'].sum())
        lo, hi = wilson(k, n)
        in_common = g['planner'].iloc[0] in compared
        row = {'robot': robot, 'solver': solver, 'gamma': gamma, 'goals': n, 'successes': k, 'success_rate': k / n,
               'ci_lo': lo, 'ci_hi': hi, 'no_path': int((g['failure'] == 'no_path').sum()),
               'invalid_path': int((g['failure'] == 'invalid_path').sum()), 'common_goals': len(common) if in_common else 0}
        c = g[g['query'].isin(common)] if in_common else g.iloc[:0]
        for m in ('time_ms', 'joint_dist', 'ee_pos_dist', 'ee_rot_dist', 'pos_error'):
            row[m], row[m + '_q1'], row[m + '_q3'] = quartiles(c[m])
        rows.append(row)
summary = pd.DataFrame(rows)
summary.to_csv(os.path.join(output_dir, 'approach_gamma_summary.csv'), index=False, float_format='%.6g')


# -----------------------------------------------------------------------
# Plots
# -----------------------------------------------------------------------
def plot(ax, robot, solver, x, y, y_lo, y_hi):
    line_style, filled, shift = SOLVERS[solver]
    color = ROBOT_COLORS[robot]
    ax.errorbar(x * shift, y, yerr=[y - y_lo, y_hi - y], fmt='none', ecolor=color, elinewidth=1.8, capsize=4,
                alpha=ALPHA_SCATTER, zorder=2)
    ax.plot(x * shift, y, line_style, color=color, linewidth=LINE_WIDTH * 0.6, alpha=ALPHA_LINE, zorder=2)
    ax.scatter(x * shift, y, s=SCATTER_SIZE, alpha=ALPHA_SCATTER if filled else 1.0, zorder=3,
               facecolors=color if filled else 'white', edgecolors='black' if filled else color,
               linewidth=0.5 if filled else 2.0)


def finish(ax, ylabel, title, name):
    ax.set_xscale('log')
    ax.set_xlabel(r'Approach Weighting Parameter $\gamma$, m/rad',
                  fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
    ax.set_ylabel(ylabel, fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
    ax.tick_params(labelsize=TICK_LABEL_FONTSIZE)
    ax.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)
    handles = [Line2D([], [], color=ROBOT_COLORS[robot], linestyle=SOLVERS[solver][0], linewidth=LINE_WIDTH * 0.6,
                      marker='o', markersize=9, markerfacecolor=ROBOT_COLORS[robot] if SOLVERS[solver][1] else 'white',
                      label=f'{ROBOTS[robot]}, {solver}')
               for robot in ROBOTS if robot in set(df['robot']) for solver in SOLVERS]
    ax.legend(handles=handles, fontsize=LEGEND_FONTSIZE - 2, framealpha=0.9, edgecolor='black',
              loc='upper center', bbox_to_anchor=(0.5, -0.2), ncol=2)
    if ADD_TITLE:
        ax.set_title(title, fontsize=TITLE_FONTSIZE, fontweight=TITLE_FONTWEIGHT, pad=10)
    for lbl in ax.get_xticklabels() + ax.get_yticklabels():
        lbl.set_fontweight(TICK_LABEL_FONTWEIGHT)
    for ext in ('png', 'pdf'):
        ax.figure.savefig(os.path.join(output_dir, f'{name}.{ext}'), dpi=300, bbox_inches='tight')
    print(f'Plot saved to {os.path.join(output_dir, name)}.png')


groups = [(robot, solver, summary[(summary['robot'] == robot) & (summary['solver'] == solver)].sort_values('gamma'))
          for robot in ROBOTS for solver in SOLVERS]
groups = [g for g in groups if not g[2].empty]

# Plot 1: Success rate
fig1, ax1 = plt.subplots(figsize=(7.5, 5), facecolor=FIGURE_FACECOLOR)
ax1.set_facecolor(AXES_FACECOLOR)
for robot, solver, d in groups:
    plot(ax1, robot, solver, *(d[c].to_numpy() for c in ('gamma', 'success_rate', 'ci_lo', 'ci_hi')))
ax1.set_ylim(-0.04, 1.04)
finish(ax1, 'Success Rate', r'$\gamma$ Sensitivity Study Success Rates', 'approach_gamma_success_rates')

# Plot 2: Planning time. Variants below MIN_SUCCESS_RATE have no comparable time and are drawn on a line above the others.
fig2, ax2 = plt.subplots(figsize=(7.5, 5), facecolor=FIGURE_FACECOLOR)
ax2.set_facecolor(AXES_FACECOLOR)
ax2.set_yscale('log')
ceiling = 4.0 * summary['time_ms_q3'].max()
for robot, solver, d in groups:
    left_out = (d['success_rate'] < MIN_SUCCESS_RATE).to_numpy()
    time, lo, hi = (np.where(left_out, ceiling, d[c]) for c in ('time_ms', 'time_ms_q1', 'time_ms_q3'))
    plot(ax2, robot, solver, d['gamma'].to_numpy(), time, lo, hi)
if (summary['success_rate'] < MIN_SUCCESS_RATE).any():
    ax2.axhline(y=ceiling, color='gray', linestyle=':', linewidth=LINE_WIDTH * 0.5, alpha=0.8, zorder=1)
    ax2.text(summary['gamma'].min(), ceiling * 1.15, 'Max Iterations Reached', fontsize=LEGEND_FONTSIZE,
             color='dimgray', fontstyle='italic', verticalalignment='bottom')
    ax2.set_ylim(top=ceiling * 2.5)
# No tick labels above the measured times, where the axis has no meaning
ax2.yaxis.set_major_formatter(lambda y, _: f'{y:g}' if y < ceiling else '')
finish(ax2, 'Median Planning Time (ms)', r'$\gamma$ Sensitivity Study Planning Times', 'approach_gamma_planning_times')
