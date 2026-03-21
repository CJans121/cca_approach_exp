##########################################################################
# Description: This script reads planner metrics summary CSV files for two
# robot platforms (Spot Arm 6-DoF and Kinova Gen3 7-DoF), extracts
# CCA-Approach gamma sweep results, and plots success rate and average
# planning time as a function of gamma on a shared log-scale x-axis with
# dual y-axes. Plot style matches the existing task_data_plotter.py style.
# Usage: python gamma_sensitivity_plotter.py
# Input files (must be in the same directory as this script):
#   planner_metrics_overall_threshold_summary_spot_arm.csv
#   planner_metrics_overall_threshold_summary_kinova.csv
##########################################################################

import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import re
import os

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

# Colors: success rate uses blue family, planning time uses red/orange family
COLOR_SPOT_SUCCESS   = '#1f77b4'   # blue  (matches COLOR_ACTUAL)
COLOR_KINOVA_SUCCESS = '#2ca02c'   # green (matches COLOR_ERROR)
COLOR_SPOT_TIME      = '#d62728'   # red   (matches COLOR_PREDICTED)
COLOR_KINOVA_TIME    = '#ff7f0e'   # orange

FIGURE_FACECOLOR = 'white'
AXES_FACECOLOR   = '#f8f9fa'

ADD_TITLE = True

# -----------------------------------------------------------------------
# Helper: parse gamma value from planner name string
# e.g. "CCA_ROT_g0.001" -> 0.001
# -----------------------------------------------------------------------
def parse_gamma(planner_name: str) -> float | None:
    match = re.search(r'_g([0-9]+(?:\.[0-9]+)?(?:e[+-]?[0-9]+)?)$',
                      planner_name, re.IGNORECASE)
    if match:
        return float(match.group(1))
    return None

# -----------------------------------------------------------------------
# Load and filter data
# -----------------------------------------------------------------------
script_dir = os.path.dirname(os.path.abspath(__file__))

spot_file   = os.path.join(script_dir,
    'planner_metrics_overall_threshold_summary_spot_arm.csv')
kinova_file = os.path.join(script_dir,
    'planner_metrics_overall_threshold_summary_kinova.csv')

df_spot   = pd.read_csv(spot_file,   header=1)
df_kinova = pd.read_csv(kinova_file, header=1)

# Drop rows where 'planner' is NaN or empty (trailing stats/blank rows)
df_spot   = df_spot[df_spot['planner'].notna() & (df_spot['planner'].str.strip() != '')].reset_index(drop=True)
df_kinova = df_kinova[df_kinova['planner'].notna() & (df_kinova['planner'].str.strip() != '')].reset_index(drop=True)

# Parse gamma from planner column and keep only CCA gamma-sweep rows
for df in (df_spot, df_kinova):
    df['gamma'] = df['planner'].apply(parse_gamma)

df_spot_gamma   = df_spot.dropna(subset=['gamma']).sort_values('gamma').reset_index(drop=True)
df_kinova_gamma = df_kinova.dropna(subset=['gamma']).sort_values('gamma').reset_index(drop=True)

if df_spot_gamma.empty or df_kinova_gamma.empty:
    raise ValueError(
        "No gamma sweep rows found. Check that planner names follow the "
        "pattern 'CCA_ROT_g<value>' in the CSV files."
    )

# -----------------------------------------------------------------------
# Data extraction
# -----------------------------------------------------------------------
gamma_spot   = df_spot_gamma['gamma'].values
gamma_kinova = df_kinova_gamma['gamma'].values

success_spot   = df_spot_gamma['success_rate'].values
success_kinova = df_kinova_gamma['success_rate'].values

time_spot   = df_spot_gamma['avg_planning_time'].values
time_kinova = df_kinova_gamma['avg_planning_time'].values

# -----------------------------------------------------------------------
# Plot 1: Success Rate  (matches figsize and subplot grid of reference)
# -----------------------------------------------------------------------
fig1 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax1  = fig1.add_subplot(221, facecolor=AXES_FACECOLOR)

ax1.plot(gamma_spot, success_spot,
         '-', color=COLOR_SPOT_SUCCESS,
         linewidth=LINE_WIDTH, alpha=ALPHA_LINE, zorder=2)
ax1.scatter(gamma_spot, success_spot,
            c=COLOR_SPOT_SUCCESS, s=SCATTER_SIZE,
            alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5,
            zorder=3, label='Spot Arm (6-DoF)')

ax1.plot(gamma_kinova, success_kinova,
         '-', color=COLOR_KINOVA_SUCCESS,
         linewidth=LINE_WIDTH, alpha=ALPHA_LINE, zorder=2)
ax1.scatter(gamma_kinova, success_kinova,
            c=COLOR_KINOVA_SUCCESS, s=SCATTER_SIZE,
            alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5,
            zorder=3, label='Kinova Gen3 (7-DoF)')

ax1.set_xscale('log')
ax1.set_xlabel(r'Approach Weighting Parameter $\gamma$, m/rad',
               fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.set_ylabel('Average Success Rate',
               fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax1.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax1.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax1.spines['top'].set_visible(False)
ax1.spines['right'].set_visible(False)
ax1.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')

if ADD_TITLE:
    ax1.set_title(r'$\gamma$ Sensitivity Study Success Rates', fontsize=TITLE_FONTSIZE,
                  fontweight=TITLE_FONTWEIGHT, pad=10)

# Apply font weight to tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for lbl in ax.get_xticklabels() + ax.get_yticklabels():
            lbl.set_fontweight(TICK_LABEL_FONTWEIGHT)

plt.tight_layout()
plt.savefig('approach_gamma_success_rates.png', dpi=300, bbox_inches='tight')
print("Plot saved to approach_gamma_success_rates.png")

# -----------------------------------------------------------------------
# Plot 2: Average Planning Time
# Timeout values (1.0 in CSV) are remapped to TIMEOUT_PLOT_VALUE (0.25)
# for display. A white box with zigzag edges is superimposed on the
# y-axis spine to indicate the axis is not continuous. The 0.25 tick
# label is suppressed and the ceiling is labeled "Max Iterations Reached".
# -----------------------------------------------------------------------
TIMEOUT_PLACEHOLDER = 1.0
TIMEOUT_PLOT_VALUE  = 0.25

time_spot_plot   = np.where(time_spot   >= TIMEOUT_PLACEHOLDER,
                            TIMEOUT_PLOT_VALUE, time_spot)
time_kinova_plot = np.where(time_kinova >= TIMEOUT_PLACEHOLDER,
                            TIMEOUT_PLOT_VALUE, time_kinova)

valid_max = max(
    time_spot_plot[time_spot_plot < TIMEOUT_PLOT_VALUE].max(),
    time_kinova_plot[time_kinova_plot < TIMEOUT_PLOT_VALUE].max()
)

Y_TOP   = TIMEOUT_PLOT_VALUE * 1.18
Y_BREAK_CENTER = (valid_max * 1.25 + TIMEOUT_PLOT_VALUE * 0.85) / 2

fig2 = plt.figure(figsize=(14, 11), facecolor=FIGURE_FACECOLOR)
ax2  = fig2.add_subplot(221, facecolor=AXES_FACECOLOR)

x_min = min(gamma_spot.min(), gamma_kinova.min())

ax2.plot(gamma_spot, time_spot_plot,
         '-', color=COLOR_SPOT_TIME,
         linewidth=LINE_WIDTH, alpha=ALPHA_LINE, zorder=2)
ax2.scatter(gamma_spot, time_spot_plot,
            c=COLOR_SPOT_TIME, s=SCATTER_SIZE,
            alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5,
            zorder=3, label='Spot Arm (6-DoF)')

ax2.plot(gamma_kinova, time_kinova_plot,
         '-', color=COLOR_KINOVA_TIME,
         linewidth=LINE_WIDTH, alpha=ALPHA_LINE, zorder=2)
ax2.scatter(gamma_kinova, time_kinova_plot,
            c=COLOR_KINOVA_TIME, s=SCATTER_SIZE,
            alpha=ALPHA_SCATTER, edgecolors='black', linewidth=0.5,
            zorder=3, label='Kinova Gen3 (7-DoF)')

# Ceiling dashed line and label
ax2.axhline(y=TIMEOUT_PLOT_VALUE, color='gray', linestyle='--',
            linewidth=LINE_WIDTH * 0.8, alpha=0.8, zorder=2)
ax2.text(x_min * 1.5, TIMEOUT_PLOT_VALUE * 1.02, 'Max Iterations Reached',
         fontsize=LEGEND_FONTSIZE, color='gray', fontstyle='italic',
         verticalalignment='bottom')

ax2.set_xscale('log')
ax2.set_ylim(0, Y_TOP)
ax2.set_xlabel(r'Approach Weighting Parameter $\gamma$, m/rad',
               fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax2.set_ylabel('Average Planning Time (s)',
               fontsize=AXIS_LABEL_FONTSIZE, fontweight=AXIS_LABEL_FONTWEIGHT)
ax2.tick_params(labelsize=TICK_LABEL_FONTSIZE)
ax2.grid(True, alpha=GRID_ALPHA, linestyle=GRID_LINESTYLE, linewidth=GRID_LINEWIDTH)
ax2.spines['top'].set_visible(False)
ax2.spines['right'].set_visible(False)
ax2.legend(fontsize=LEGEND_FONTSIZE, framealpha=0.9, edgecolor='black')

# Suppress the 0.25 tick label
ax2.figure.canvas.draw()   # force tick computation
new_ticks  = [t for t in ax2.get_yticks()
              if 0 <= t <= Y_TOP and abs(t - TIMEOUT_PLOT_VALUE) > 0.005]
ax2.set_yticks(new_ticks)

# --- Superimposed break box on the y-axis spine ---
# Everything is in axes-fraction coordinates via ax2.transAxes
# Convert Y_BREAK_CENTER to axes fraction
y_lo_data = valid_max * 1.10
y_hi_data = TIMEOUT_PLOT_VALUE * 0.88
y_lo_ax = y_lo_data / Y_TOP
y_hi_ax = y_hi_data / Y_TOP
y_mid_ax = (y_lo_ax + y_hi_ax) / 2
box_h = y_hi_ax - y_lo_ax        # height of white box in axes fraction
box_w = 0.055                     # width of white box in axes fraction

import matplotlib.patches as mpatches
# White rectangle blanks out the spine in the break zone
rect = mpatches.Rectangle(
    (-box_w / 2, y_lo_ax), box_w, box_h,
    transform=ax2.transAxes,
    facecolor='white', edgecolor='none',
    clip_on=False, zorder=7
)
ax2.add_patch(rect)

# Two zigzag slash pairs at top and bottom edges of the box
dz_x = box_w / 2       # half-width of each slash
dz_y = box_h * 0.35    # half-height of each slash
for y_edge in [y_lo_ax, y_hi_ax]:
    # White backing (thicker) then black line on top
    for lw, col, zo in [(4, 'white', 7), (1.5, 'black', 8)]:
        ax2.plot([-dz_x, dz_x], [y_edge - dz_y, y_edge + dz_y],
                 transform=ax2.transAxes,
                 color=col, linewidth=lw,
                 clip_on=False, zorder=zo)

if ADD_TITLE:
    ax2.set_title(r'$\gamma$ Sensitivity Study Planning Times', fontsize=TITLE_FONTSIZE,
                  fontweight=TITLE_FONTWEIGHT, pad=10)

# Apply font weight to tick labels
for fig_num in plt.get_fignums():
    fig = plt.figure(fig_num)
    for ax in fig.axes:
        for lbl in ax.get_xticklabels() + ax.get_yticklabels():
            lbl.set_fontweight(TICK_LABEL_FONTWEIGHT)

plt.tight_layout()
plt.savefig('approach_gamma_planning_times.png', dpi=300, bbox_inches='tight')
print("Plot saved to approach_gamma_planning_times.png")

plt.show()
