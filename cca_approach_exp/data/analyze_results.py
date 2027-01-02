"""Makes all tables, figures and summaries in the output directory from the result CSVs of cca_approach_exp, in one run.

Usage: python analyze_results.py [data dir] [output dir] [--robots spot_arm kinova spot_body_arm]
Defaults: revision/ next to this script, analysis/ in the data directory, and all robots. --robots sets the robots that appear in
every table and figure. In the file names, <robot> is spot for spot_arm. Robots can have different planners, e.g. without RRTstar and
PRMstar.

Reads planner_metrics_<experiment>_<robot>.csv, where every query has its own start, and skips missing experiments:
  pose_goal      table_pose_goal.tex, fig_pose_goal, pose_goal_summary.csv
  full_sequence  table_full_sequence.tex   main comparison: MoveIt + CCA (projection) vs. Unified (LC-IK)
                 table_ablation_solver.tex   ablation 1: projection vs. LC-IK after the same MoveIt approach
                 table_ablation_unified.tex  ablation 2: MoveIt + CCA (LC-IK) vs. Unified (LC-IK)
                 table_free_grasp.tex, free_grasp_summary.csv   Unified with a fixed and with a free grasp, on the
                                             rotation and screw tasks. The free grasp is in no other table.
                 failure_causes_summary.csv  joints beyond their limits and colliding links at the waypoint where the check of
                                             Unified stopped, from failure_causes_full_sequence_<robot>.csv
                 table_arrival.tex, fig_arrival, arrival_summary.csv   where tasks fail: in the approach, or after reaching the
                                             grasp, from where the post-grasp motion was not possible
                 table_arrival_breakdown.tex, arrival_breakdown.csv   the second case by affordance type and cause
                 table_arrival_joints.tex    the same by failing joint, which is recorded for Unified only
                 full_sequence_text.tex, fig_full_sequence, full_sequence_summary.csv
  pose_goal      fig_ee_paths, ee_paths_summary.csv   end-effector paths of CCA and RRTConnect on one Spot arm goal, from
                                         trajectories_pose_goal_spot.csv, which the node writes with pose_goal
  both           path_rule_summary.csv   effect of the joint jump rule, and success at other thresholds
                 waypoint_summary.csv    raw waypoints per path, their spacing, and the time of the waypoint check of CCA and Pilz
                 planning_time_breakdown.csv   median planning time of CCA and Pilz LIN with and without that check, on the
                                         queries every method solved
                 table_hybrid.tex, hybrid_summary.csv   CCA (Unified) with RRTConnect as the fallback, computed from the
                                         results of the two, next to both. Also a row in the tables above. For full
                                         sequences also the full system, whose Unified has the free grasp where there is one.
                 table_body_motion.tex   for robots with a mobile body: distances of the arm joints and of the body, separately. In
                                         all other tables, the joint distance of such a robot is the one of its arm joints.
  gamma          approach_gamma_planning_times, approach_gamma_success_rates, approach_gamma_summary.csv, from
                 approach_gamma/plot_approach_gamma_sensitivity.py
  unrestricted   from planner_metrics_pose_goal_unrestricted_<robot>.csv: the outputs of pose_goal and both for these, in
                 unrestricted/ of the output directory, without the hybrid
  real_tasks     table_real_tasks.tex, real_tasks_summary.csv   planning times of the five real-robot tasks, next to the draft's
                 real_tasks_path_comparison.csv   largest joint difference between the paths of LC-IK and projection
                 from real_tasks_times.csv and real_tasks_paths.csv of cca_approach_demo
full_sequence also needs failure_causes_full_sequence_<robot>.csv, which the node writes with it.
The list of all outputs is in revision/README.md. The same CSVs give the same files, byte by byte, with the same package versions.

Statistics: success over all queries with 95% Wilson intervals. Times and distances are medians [IQR] over the queries that
every method in the experiment solved (all methods of full_sequence, ablations included, so that its tables agree).
Ablation 1 compares the post-grasp phase alone, over the tasks that both solvers solve after that approach.
"""
import math
import os
import subprocess
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from experiment_data import (BODY_METRICS, FAILURES, MAX_JOINT_STEP, METRICS, MOBILE_ROBOTS, ROBOTS, jump_rule_applies,  # noqa: E402
                             load_full_sequence, load_pose_goals, parse_args, quartiles, save_figure, solved_by_all, successes_at, wilson)

COMPARED = ['time_ms', 'joint_dist', 'ee_pos_dist', 'ee_rot_dist']
HEADERS = ['Time (ms)', 'Joint dist. (rad)', 'EE pos. dist. (m)', 'EE rot. dist. (rad)']
SAMPLING = ['RRT', 'RRTstar', 'RRTConnect', 'PRM', 'PRMstar']
CARTESIAN = ['CartesianPath', 'LIN']
GROUPS = {'sampling-based': SAMPLING, 'Cartesian': CARTESIAN}
NAMES = {'RRTstar': 'RRT*', 'PRMstar': 'PRM*', 'CartesianPath': 'Cartesian path', 'LIN': 'Pilz LIN'}
CCA = 'CCA-Approach'
UNIFIED, PROJECTION, LC_IK = 'Unified', 'MoveIt+CCA_PROJ', 'MoveIt+CCA_LC'
FREE_GRASP = 'Unified_free'
HERE = os.path.dirname(os.path.abspath(__file__))
FALLBACK = 'RRTConnect'
CCA_HYBRID = f'CCA + {FALLBACK} fallback'
UNIFIED_HYBRID = f'Unified + MoveIt ({FALLBACK}) + CCA (LC-IK) fallback'
FULL_SYSTEM = f'Full system: Unified (free grasp) + MoveIt ({FALLBACK}) + CCA (LC-IK) fallback'
FREE_GRASPS = [0] + [sign * t for t in range(45, 360, 45) for sign in (1, -1)]  # As in cca_approach_exp_node.cpp


# ---------------------------------------- Formatting ----------------------------------------
def num(v, digits=3):
    """Number with the given significant digits and without an exponent."""
    if math.isnan(v):
        return '--'
    if v == int(v) and (v == 0 or abs(v) >= 10):
        return str(int(v))  # Counts
    return f'{v:.{max(0, digits - 1 - math.floor(math.log10(abs(v))))}f}'


def median_iqr(values):
    median, q1, q3 = quartiles(values)
    return '--' if math.isnan(median) else f'{num(median)} [{num(q1)}, {num(q3)}]'


def rate(successes, n):
    if n == 0:
        return '--'
    lo, hi = wilson(successes, n)
    return f'{100 * successes / n:.1f} [{100 * lo:.1f}, {100 * hi:.1f}]'


def success(g):
    return rate(int(g['success'].sum()), len(g))


def base_name(planner):
    """Planner ID without the Kinova config's suffix."""
    return planner.replace('kConfigDefault', '')


def name(planner):
    return NAMES.get(planner, planner)


def write_table(path, caption, label, header, sections):
    """Writes a two-column-wide LaTeX table with one section per robot."""
    for _, rows in sections:
        assert all(len(row) == len(header) for row in rows)
    lines = ['% Generated by analyze_results.py. Needs booktabs and graphicx.', r'\begin{table*}[t]', r'\centering',
             rf'\caption{{{caption}}}', rf'\label{{{label}}}', r'\resizebox{\textwidth}{!}{%',
             rf'\begin{{tabular}}{{l{"c" * (len(header) - 1)}}}', r'\toprule', ' & '.join(header) + r' \\']
    for title, rows in sections:
        lines += [r'\midrule', rf'\multicolumn{{{len(header)}}}{{l}}{{\textbf{{{title}}}}} \\']
        lines += [' & '.join(row) + r' \\' for row in rows]
    lines += [r'\bottomrule', r'\end{tabular}}', r'\end{table*}', '']
    with open(path, 'w') as f:
        f.write('\n'.join(lines))
    print(f'Wrote {path}')


def normalized_rows(proposed, medians, nof_columns_before):
    """Medians of the proposed method over the best median of each group of baselines, one row per group."""
    rows = []
    for group, planners in GROUPS.items():
        present = [medians[p] for p in planners if p in medians]
        if present:
            cells = [num(medians[proposed][m] / min(b[m] for b in present)) for m in COMPARED]
            rows.append([f'{proposed} / best {group}'] + ['--'] * nof_columns_before + cells)
    return rows


def medians_of(groups, common):
    return {key: {m: quartiles(g.loc[g['query'].isin(common), m])[0] for m in COMPARED} for key, g in groups.items()}


def summary_row(g, common, **keys):
    """Everything about one method, for the summary CSVs. Columns ending in _own are over the method's own successes."""
    n, k = len(g), int(g['success'].sum())
    lo, hi = wilson(k, n)
    row = {**keys, 'queries': n, 'successes': k, 'success_rate': k / n if n else float('nan'), 'ci_lo': lo, 'ci_hi': hi,
           **{f: int((g['failure'] == f).sum()) for f in FAILURES},
           'common_queries': len(common)}
    c = g[g['query'].isin(common)]
    for m in [*METRICS.values(), *BODY_METRICS.values()]:
        row[m], row[m + '_q1'], row[m + '_q3'] = quartiles(c[m])
    row['time_ms_own'], row['time_ms_own_q1'], row['time_ms_own_q3'] = quartiles(g['time_ms'])
    return row


def check_complete(df, key):
    """Every method must have a result for every query of its robot, otherwise success rates do not compare."""
    for robot, d in df.groupby('robot'):
        counts = d.groupby(key)['query'].nunique()
        if counts.nunique() > 1:
            raise ValueError(f'Methods have different numbers of queries on {robot}:\n{counts}')


# ---------------------------------------- Figures ----------------------------------------
plt.rcParams.update({'font.size': 8.5, 'axes.facecolor': '#f8f9fa', 'axes.edgecolor': '#3a3a3a', 'axes.grid': True,
                     'axes.labelweight': 'bold', 'axes.titleweight': 'bold', 'grid.color': '#dfe2e6', 'axes.axisbelow': True,
                     'axes.spines.top': False, 'axes.spines.right': False, 'pdf.fonttype': 42, 'ps.fonttype': 42})


def plot_methods(panels, proposed, n_by_robot, path):
    """Success rate with Wilson intervals and median time with IQR, one row of panels per robot.
    panels: robot -> [(label, all results, results on the common queries)]"""
    nof_rows = max(len(rows) for rows in panels.values())
    fig, axes = plt.subplots(len(panels), 2, figsize=(7.16, len(panels) * (0.75 + 0.2 * nof_rows)), sharex='col',
                             squeeze=False, height_ratios=[len(rows) + 0.2 for rows in panels.values()])
    for (ax_rate, ax_time), (robot, rows) in zip(axes, panels.items()):
        for i, (label, g, c) in enumerate(rows):
            color = '#d62728' if label == proposed else '#59626d'
            y, k, n = len(rows) - 1 - i, int(g['success'].sum()), len(g)
            lo, hi = wilson(k, n)
            median, q1, q3 = quartiles(c['time_ms'])
            for ax, x, left, right in ((ax_rate, 100 * k / n, 100 * lo, 100 * hi), (ax_time, median, q1, q3)):
                ax.plot([left, right], [y, y], color=color, linewidth=1.6, solid_capstyle='butt')
                ax.plot(x, y, 'o', color=color, markersize=5.5, markeredgecolor='white', markeredgewidth=0.7)
        for ax in (ax_rate, ax_time):
            ax.set_ylim(-0.6, len(rows) - 0.4)
            ax.grid(axis='y', visible=False)
        ax_rate.set_yticks(range(len(rows) - 1, -1, -1), [r[0] for r in rows])
        ax_time.set_yticks(range(len(rows) - 1, -1, -1), [''] * len(rows))
        ax_rate.set_title(f'{ROBOTS[robot]}, n = {n_by_robot[robot][0]}', fontsize=8.5, loc='left')
        ax_time.set_title(f'{n_by_robot[robot][1]} solved by all methods', fontsize=8.5, loc='left')
    axes[0][0].set_xlim(0, 104)
    axes[0][1].set_xscale('log')
    axes[0][1].xaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter('%g'))
    axes[-1][0].set_xlabel('Success rate (%), 95% interval')
    axes[-1][1].set_xlabel('Planning time (ms), median and IQR')
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        save_figure(fig, f'{path}.{ext}')
    plt.close(fig)
    print(f'Wrote {path}.png')


# ---------------------------------------- Hybrid ----------------------------------------
def failed_cca_times(g):
    """Time of CCA's failed pose goals. In CSVs from before the node recorded it: the recorded time of their own waypoint check plus the
    median time of everything else over the solved goals. That part hardly varies, since every path has the same waypoints."""
    failed = g[~g['success']]
    if g['elapsed_ms'].notna().all():
        return failed['elapsed_ms']
    assert failed['raw_points'].notna().all(), 'Only for complete paths'
    return failed['check_ms'] + (g['time_ms'] - g['check_ms'])[g['success']].median()


def make_hybrid(first, first_failed_ms, fallback):
    """Takes the result of the first method if it succeeded, otherwise the one of the fallback, with the time of both.
    first_failed_ms: time of the first method's failed queries, by the index of first."""
    first, fallback = first.assign(failed_ms=first_failed_ms).set_index('query'), fallback.set_index('query')
    assert first.index.is_unique and set(first.index) == set(fallback.index)
    hybrid = fallback.loc[first.index].copy()
    hybrid['time_ms'] += first['failed_ms']
    hybrid[first['success']] = first.loc[first['success'], hybrid.columns]
    return hybrid.assign(success=hybrid['success'].astype(bool)).reset_index()


def hybrid_rows(robot, experiment, groups, firsts, common):
    """Rows of table_hybrid and hybrid_summary. groups: name -> results. firsts: name of each hybrid -> results of its first
    method, without the fallback."""
    rows, summary = [], []
    for label, g in groups.items():
        own, c = g[g['success']], g[g['query'].isin(common)]
        k, n = len(own), len(g)
        alone = int(firsts[label]['success'].sum()) if label in firsts else None
        if label in firsts and not set(common) <= set(firsts[label].loc[firsts[label]['success'], 'query']):
            print(f'NOTE: {label} needs the fallback on some of the common queries ({robot})')
        rows.append([label, success(g), '--' if alone is None else f'{100 * alone / n:.1f}', num(own['time_ms'].median()),
                     num(own['time_ms'].mean()), median_iqr(own['joint_dist']), median_iqr(c['joint_dist'])])
        lo, hi = wilson(k, n)
        summary.append({'experiment': experiment, 'robot': robot, 'method': label, 'queries': n, 'successes': k,
                        'success_rate': k / n, 'ci_lo': lo, 'ci_hi': hi,
                        'solved_by_first_alone': alone, 'fraction_solved_by_first_alone': None if alone is None else alone / n,
                        'time_ms_median': own['time_ms'].median(), 'time_ms_mean': own['time_ms'].mean(),
                        'joint_dist_median': own['joint_dist'].median(), 'common_queries': len(common),
                        'time_ms_median_common': c['time_ms'].median(), 'time_ms_mean_common': c['time_ms'].mean(),
                        'joint_dist_median_common': c['joint_dist'].median()})
    return rows, summary


def write_hybrid(results, out):
    """results: list of (title, rows, summary), one per experiment and robot"""
    write_table(os.path.join(out, 'table_hybrid.tex'),
                f'CCA-Approach and Unified with {FALLBACK} as the fallback, computed from the separate results of the two: if the '
                'first method fails, the result of the fallback counts, with the time of both. Success rates have 95\\% Wilson '
                'intervals. The next column is the share of all queries that the first method solved without the fallback. Times '
                'and the first joint distance are over the queries that each method solved, the last column over those that '
                'every planner of the experiment solved, where no fallback is needed. The full system plans rotation and screw '
                'tasks with the free grasp, whose candidates run in parallel, and translation tasks with the fixed grasp; '
                'all other rows have the fixed grasp.', 'tab:hybrid',
                ['Method', 'Success (\\%)', 'Without fallback (\\%)', 'Median time (ms)', 'Mean time (ms)',
                 'Joint dist., solved (rad)', 'Joint dist., common (rad)'], [(title, rows) for title, rows, _ in results])
    pd.DataFrame([row for _, _, summary in results for row in summary]).to_csv(
        os.path.join(out, 'hybrid_summary.csv'), index=False, float_format='%.6g')


HYBRID_NOTE = ('The row with the fallback takes the result of {} if {} fails, with the time of both; on the queries that every method '
               'solved it never needs it, see Table~\\ref{{tab:hybrid}} for its time over all queries.')


# ---------------------------------------- Pose goals ----------------------------------------
def analyze_pose_goals(df, out, unrestricted=False):
    """unrestricted: the run without start and goal criteria. It gets no hybrid, whose times need complete paths of CCA."""
    df['planner'] = df['planner'].map(base_name).replace('CCA_ROT', CCA)
    check_complete(df, 'planner')
    sections, panels, sizes, summary, hybrids = [], {}, {}, [], []
    for robot, d in df.groupby('robot', sort=False):
        common = solved_by_all(d, 'planner')
        groups = {p: d[d['planner'] == p] for p in [CCA] + SAMPLING + CARTESIAN if p in set(d['planner'])}
        rows = []
        for planner, g in groups.items():
            c = g[g['query'].isin(common)]
            rows.append([name(planner), success(g)] + [median_iqr(c[m]) for m in COMPARED + ['waypoints']])
            summary.append(summary_row(g, common, robot=robot, planner=planner))
        if not unrestricted:
            hybrid = make_hybrid(groups[CCA], failed_cca_times(groups[CCA]), groups[FALLBACK])
            c = hybrid[hybrid['query'].isin(common)]
            rows.insert(1, [CCA_HYBRID, success(hybrid)] + [median_iqr(c[m]) for m in COMPARED + ['waypoints']])
            hybrids.append((f'Pose goals, {ROBOTS[robot]}', *hybrid_rows(
                robot, 'pose_goal', {CCA: groups[CCA], FALLBACK: groups[FALLBACK], CCA_HYBRID: hybrid},
                {CCA_HYBRID: groups[CCA]}, common)))
        rows += [row + ['--'] for row in normalized_rows(CCA, medians_of(groups, common), 1)]
        n = d['query'].nunique()
        sections.append((f'{ROBOTS[robot]}: {n} goals, {len(common)} solved by all', rows))
        sizes[robot] = (n, len(common))
        panels[robot] = [(name(p), g, g[g['query'].isin(common)]) for p, g in groups.items()]
    write_table(os.path.join(out, 'table_pose_goal.tex'),
                'Pose-goal planning' + (', starts and goals without the criteria' if unrestricted else '') + '. Success rate over all goals with its 95\\% Wilson interval; all other columns are '
                'medians [IQR] over the goals that every planner solved. The last rows of each robot divide the median of '
                f'{CCA} by the best median among the sampling-based and among the Cartesian planners. '
                + ('' if unrestricted else HYBRID_NOTE.format(FALLBACK, CCA)),
                'tab:pose_goal' + ('_unrestricted' if unrestricted else ''), ['Planner', 'Success (\\%)'] + HEADERS + ['Waypoints'], sections)
    pd.DataFrame(summary).to_csv(os.path.join(out, 'pose_goal_summary.csv'), index=False, float_format='%.6g')
    plot_methods(panels, CCA, sizes, os.path.join(out, 'fig_pose_goal'))
    return hybrids


# ---------------------------------------- Full sequence ----------------------------------------
def analyze_full_sequence(df, free_grasp, out):
    """free_grasp: results of Unified with a free grasp, only for the full system"""
    df['approach_planner'] = df['approach_planner'].map(base_name)
    df['key'] = df['method'] + ' ' + df['approach_planner']
    check_complete(df[df['phase'] == 'full'], 'key')
    main, solver, unified, text, panels, sizes, summary, hybrids = [], [], [], [], {}, {}, [], []
    for robot, d in df.groupby('robot', sort=False):
        planners = [p for p in SAMPLING + CARTESIAN if p in set(d['approach_planner'])]

        def get(method, planner, phase):
            return d[(d['method'] == method) & (d['approach_planner'] == planner) & (d['phase'] == phase)]

        full = d[d['phase'] == 'full']
        common = solved_by_all(full, 'key')
        uni = get(UNIFIED, 'CCA', 'full')
        uni_solved = set(uni.loc[uni['success'], 'query'])
        n = len(uni)

        def result_row(label, method, planner):
            post = get(method, planner, 'post_grasp')
            g = get(method, planner, 'full')
            c = g[g['query'].isin(common)]
            return [label, success(g), success(get(method, planner, 'approach')),
                    success(post[post['failure'] != 'not_attempted'])] + [median_iqr(c[m]) for m in COMPARED]

        def only_solved(method, planner):
            """Tasks that only Unified solves, and that only the other method solves."""
            other = get(method, planner, 'full')
            other_solved = set(other.loc[other['success'], 'query'])
            return len(uni_solved - other_solved), len(other_solved - uni_solved)

        title = f'{ROBOTS[robot]}: {n} tasks, {len(common)} solved by all'
        groups = {method: {UNIFIED: uni, **{p: get(method, p, 'full') for p in planners}} for method in (PROJECTION, LC_IK)}
        medians = {method: medians_of(g, common) for method, g in groups.items()}

        # Hybrid
        fallback = get(LC_IK, FALLBACK, 'full')
        hybrid = make_hybrid(uni, uni['elapsed_ms'], fallback)
        hybrid_solved = set(hybrid.loc[hybrid['success'], 'query'])
        hybrid_cells = [median_iqr(hybrid.loc[hybrid['query'].isin(common), m]) for m in COMPARED]
        results = {UNIFIED: uni, f'MoveIt ({FALLBACK}) + CCA (LC-IK)': fallback, UNIFIED_HYBRID: hybrid}
        firsts = {UNIFIED_HYBRID: uni}
        free = free_grasp[(free_grasp['robot'] == robot) & (free_grasp['phase'] == 'full')]
        if len(free):
            # The free grasp on its tasks, the fixed one on the others (translations)
            fixed = uni[~uni['query'].isin(free['query'])]
            assert (fixed['affordance'] == 'translation').all() and (free['affordance'] != 'translation').all()
            firsts[FULL_SYSTEM] = pd.concat([free, fixed]).sort_values('query')
            results[FULL_SYSTEM] = make_hybrid(firsts[FULL_SYSTEM], firsts[FULL_SYSTEM]['elapsed_ms'], fallback)
        hybrids.append((f'Full sequences, {ROBOTS[robot]}', *hybrid_rows(robot, 'full_sequence', results, firsts, common)))

        # Main comparison
        rows = [result_row(UNIFIED, UNIFIED, 'CCA'), [UNIFIED_HYBRID, success(hybrid), '--', '--'] + hybrid_cells]
        rows += [result_row(f'MoveIt ({name(p)}) + CCA', PROJECTION, p) for p in planners]
        main.append((title, rows + normalized_rows(UNIFIED, medians[PROJECTION], 3)))
        sizes[robot] = (n, len(common))
        panels[robot] = [(UNIFIED, uni, uni[uni['query'].isin(common)])]
        panels[robot] += [(f'MoveIt ({name(p)}) + CCA', g, g[g['query'].isin(common)])
                          for p, g in groups[PROJECTION].items() if p != UNIFIED]

        # Ablation 1: the post-grasp solver, after the same approach
        rows, speedups, count_differences = [], [], []
        for p in planners:
            approach = [get(m, p, 'approach').set_index('query')[['success', 'joint_dist']] for m in (PROJECTION, LC_IK)]
            assert approach[0].equals(approach[1].loc[approach[0].index]), f'Different approach paths: {robot} {p}'
            post = [get(m, p, 'post_grasp') for m in (PROJECTION, LC_IK)]
            post = [g[g['failure'] != 'not_attempted'].set_index('query') for g in post]
            solved = [set(g.index[g['success']]) for g in post]
            both = sorted(solved[0] & solved[1])
            time = [g.loc[both, 'time_ms'] for g in post]
            speedup = quartiles(time[0] / time[1])[0]
            speedups.append(speedup)
            count_differences.append(abs(len(solved[0]) - len(solved[1])))
            rows.append([name(p), str(len(post[0]))] + [rate(len(s), len(g)) for s, g in zip(solved, post)]
                        + [f'{len(solved[0] - solved[1])} / {len(solved[1] - solved[0])}', str(len(both))]
                        + [median_iqr(t) for t in time] + [num(speedup)]
                        + [median_iqr(g.loc[both, 'joint_dist']) for g in post])
        solver.append((f'{ROBOTS[robot]}: {n} tasks', rows))

        # Ablation 2: unified planning, with LC-IK on both sides
        rows = [[UNIFIED, success(uni), '--'] + result_row('', UNIFIED, 'CCA')[4:],
                [UNIFIED_HYBRID, success(hybrid), f'{len(uni_solved - hybrid_solved)} / {len(hybrid_solved - uni_solved)}']
                + hybrid_cells]
        for p in planners:
            row = result_row(f'MoveIt ({name(p)}) + CCA (LC-IK)', LC_IK, p)
            rows.append(row[:2] + ['{} / {}'.format(*only_solved(LC_IK, p))] + row[4:])
        unified.append((title, rows + normalized_rows(UNIFIED, medians[LC_IK], 2)))

        for method, planner in [(UNIFIED, 'CCA')] + [(m, p) for m in (PROJECTION, LC_IK) for p in planners]:
            only_unified, only_this = only_solved(method, planner)
            for phase in ('approach', 'post_grasp', 'full'):
                row = summary_row(get(method, planner, phase), common, robot=robot, method=method, approach_planner=planner,
                                  phase=phase)
                if phase == 'full':
                    row.update(only_unified_solved=only_unified, only_this_solved=only_this)
                summary.append(row)

        text += full_sequence_text(robot, n, len(common), planners, groups, medians, speedups, count_differences)

    time_note = ('Times run from the planner call until the trajectory message is ready to send, summed over approach and '
                 'post-grasp.')
    common_note = 'medians [IQR] over the tasks that every method solved, including those of the ablations'
    write_table(os.path.join(out, 'table_full_sequence.tex'),
                'Full-sequence planning: unified planning with LC-IK against a MoveIt approach followed by CCA with its '
                'original projection solver [2]. Success rates have 95\\% Wilson intervals; the post-grasp rate is over the '
                f'tasks with a valid approach. Other columns: {common_note}. {time_note} The last rows of each robot divide '
                'the median of Unified by the best median among the sampling-based and among the Cartesian approach '
                'planners. ' + HYBRID_NOTE.format(f'MoveIt ({FALLBACK}) + CCA (LC-IK)', UNIFIED), 'tab:full_sequence',
                ['Method', 'Success (\\%)', 'Approach (\\%)', 'Post-grasp (\\%)'] + HEADERS, main)
    write_table(os.path.join(out, 'table_ablation_solver.tex'),
                'Ablation of the IK solver: CCA post-grasp planning with projection (P) and with LC-IK (L), both starting from '
                'the end of the same valid MoveIt approach. Success rates have 95\\% Wilson intervals. Times and distances are '
                'for the post-grasp motion alone, medians [IQR] over the tasks both solvers solved; the speedup is the median '
                'ratio per task.', 'tab:ablation_solver',
                ['Approach planner', 'Valid appr.', 'P success (\\%)', 'L success (\\%)', 'Only P / only L', 'Both',
                 'P time (ms)', 'L time (ms)', 'Speedup', 'P joint dist. (rad)', 'L joint dist. (rad)'], solver)
    write_table(os.path.join(out, 'table_ablation_unified.tex'),
                'Ablation of unified planning: a MoveIt approach followed by CCA with LC-IK against Unified, which uses LC-IK '
                'for both phases. Success rates have 95\\% Wilson intervals; the next column counts the tasks that only Unified '
                f'and that only the other method solved. Other columns: {common_note}. '
                + HYBRID_NOTE.format(f'MoveIt ({FALLBACK}) + CCA (LC-IK)', UNIFIED), 'tab:ablation_unified',
                ['Method', 'Success (\\%)', 'Only Unified / only other'] + HEADERS, unified)
    with open(os.path.join(out, 'full_sequence_text.tex'), 'w') as f:
        f.write('% Generated by analyze_results.py: the numbers for the text, to be edited into the paper.\n\n'
                + '\n\n'.join(text) + '\n')
    pd.DataFrame(summary).to_csv(os.path.join(out, 'full_sequence_summary.csv'), index=False, float_format='%.6g')
    plot_methods(panels, UNIFIED, sizes, os.path.join(out, 'fig_full_sequence'))
    return hybrids


def span(values, f=num):
    """Range of values as text, or the value if they all print the same."""
    lo, hi = f(min(values)), f(max(values))
    return lo if lo == hi else f'{lo} to {hi}'


def full_sequence_text(robot, n, nof_common, planners, groups, medians, speedups, count_differences):
    """Main comparison and the two ablations in sentences that only state the numbers."""
    def successes(method):
        return [100 * groups[method][p]['success'].mean() for p in planners]

    def percent(v):
        return f'{v:.1f}'

    def comparison(method):
        u = medians[method][UNIFIED]
        ratios = [medians[method][p]['time_ms'] / u['time_ms'] for p in planners]
        parts = [f'{num(u[m])} against {span([medians[method][p][m] for p in planners])} {unit}'
                 for m, unit in (('joint_dist', 'rad of joint distance'), ('ee_pos_dist', 'm of EE positional distance'),
                                 ('ee_rot_dist', 'rad of EE rotational distance'))]
        return (f'Over the {nof_common} tasks that every method solved, the median planning time was {num(u["time_ms"])} ms '
                f'against {span([medians[method][p]["time_ms"] for p in planners])} ms, a factor of {span(ratios)}. '
                f'The median path took {parts[0]}, {parts[1]} and {parts[2]}.')

    uni = groups[PROJECTION][UNIFIED]
    lo, hi = wilson(int(uni['success'].sum()), n)
    header = f'% {ROBOTS[robot]}\n'
    main = (f'{header}% Main comparison\nOn the {ROBOTS[robot]}, Unified (LC-IK) solved {percent(100 * uni["success"].mean())}\\% '
            f'of the {n} tasks (95\\% interval {percent(100 * lo)} to {percent(100 * hi)}\\%), and MoveIt + CCA (projection) '
            f'{span(successes(PROJECTION), percent)}\\%, depending on the approach planner.')
    abl_1 = ('% Ablation 1: solver\nAfter the same MoveIt approach, replacing projection with LC-IK changed the number of solved '
             f'post-grasp motions by at most {max(count_differences)} per approach planner and made post-grasp planning '
             f'{span(speedups)} times faster (median ratio per task).')
    abl_2 = ('% Ablation 2: unified planning\nWith LC-IK on both sides, MoveIt + CCA (LC-IK) solved '
             f'{span(successes(LC_IK), percent)}\\% of the tasks, against {percent(100 * uni["success"].mean())}\\% for Unified.')
    if nof_common:
        main += ' ' + comparison(PROJECTION)
        abl_2 += ' ' + comparison(LC_IK)
    return [main, abl_1, abl_2]


# ---------------------------------------- Free grasp ----------------------------------------
def analyze_free_grasp(df, out):
    """Unified with a fixed and with a free grasp. df has all methods, on all tasks that the free grasp was run on. For context,
    also the success of MoveIt (RRTConnect) + CCA, which has the fixed grasp."""
    full = df[df['phase'] == 'full']
    sections, summary = [], []
    for robot, d in full.groupby('robot', sort=False):
        rows = []
        for label, types in (('Rotation', ['rotation']), ('Screw', ['screw']), ('Both', ['rotation', 'screw'])):
            groups = {m: d[(d['method'] == m) & d['affordance'].isin(types)].set_index('query') for m in (UNIFIED, FREE_GRASP)}
            solved = {m: set(g.index[g['success']]) for m, g in groups.items()}
            both = sorted(solved[UNIFIED] & solved[FREE_GRASP])
            for (m, g), other, grasp in zip(groups.items(), (FREE_GRASP, UNIFIED), ('fixed', 'free')):
                assert set(g.index) == set(groups[other].index)
                own = g.loc[g['success'], 'time_ms']
                lo, hi = wilson(len(solved[m]), len(g))
                rows.append([f'{label}, Unified, {grasp} grasp', success(g), str(len(solved[m] - solved[other])),
                             median_iqr(g.loc[both, 'time_ms']), median_iqr(own), num(own.max()), num(g['elapsed_ms'].max())]
                            + [median_iqr(g.loc[both, 'joint_dist'])])
                row = {'robot': robot, 'tasks': label, 'grasp': grasp, 'queries': len(g), 'successes': len(solved[m]),
                       'success_rate': len(solved[m]) / len(g), 'ci_lo': lo, 'ci_hi': hi,
                       'only_this_solved': len(solved[m] - solved[other]), 'both_solved': len(both),
                       'time_ms_both_solved': g.loc[both, 'time_ms'].median(), 'time_ms_solved': own.median(),
                       'time_ms_solved_max': own.max(), 'time_ms_all': g['elapsed_ms'].median(),
                       'time_ms_all_max': g['elapsed_ms'].max(), **{f: int((g['failure'] == f).sum()) for f in FAILURES}}
                if grasp == 'free':
                    row.update(num_threads=int(g['num_threads'].iloc[0]), num_cores=int(g['num_cores'].iloc[0]),
                               chosen_negative=int((g['theta_grasp_deg'] < 0).sum()),
                               chosen_negative_solved=int((g.loc[g['success'], 'theta_grasp_deg'] < 0).sum()),
                               **{f'chosen_{t}': int((g['theta_grasp_deg'] == t).sum()) for t in FREE_GRASPS})
                    assert g['theta_grasp_deg'].dropna().isin(FREE_GRASPS).all()
                summary.append(row)
            for m, solver in ((PROJECTION, 'projection'), (LC_IK, 'LC-IK')):
                g = d[(d['method'] == m) & (d['approach_planner'].map(base_name) == 'RRTConnect') & d['affordance'].isin(types)]
                assert set(g['query']) == set(groups[UNIFIED].index) and g['query'].is_unique
                k = int(g['success'].sum())
                lo, hi = wilson(k, len(g))
                rows.append([f'{label}, MoveIt (RRTConnect) + CCA ({solver})', success(g)] + ['--'] * 6)
                summary.append({'robot': robot, 'tasks': label, 'grasp': f'fixed, MoveIt (RRTConnect) + CCA ({solver})',
                                'queries': len(g), 'successes': k, 'success_rate': k / len(g), 'ci_lo': lo, 'ci_hi': hi})
        sections.append((f'{ROBOTS[robot]}', rows))
    write_table(os.path.join(out, 'table_free_grasp.tex'),
                'Unified planning with a fixed grasp and with a free grasp, i.e. the first of 15 candidates planned in '
                'parallel for which approach and post-grasp pass the waypoint check and the joint jump rule: every 45$^\\circ$ about '
                'the affordance axis, reached in both directions. For context, also the success of a MoveIt approach followed by '
                'CCA with either solver, for the fixed grasp. Rotation and screw tasks only. Success '
                'rates have 95\\% Wilson intervals. Times are medians [IQR] over the tasks that both solved and over those that '
                'the method solved, and the worst case over its solved tasks and over all tasks, including failures.',
                'tab:free_grasp', ['Tasks', 'Success (\\%)', 'Only this', 'Time, both (ms)', 'Time, solved (ms)',
                                   'Worst, solved (ms)', 'Worst, all (ms)', 'Joint dist., both (rad)'], sections)
    pd.DataFrame(summary).to_csv(os.path.join(out, 'free_grasp_summary.csv'), index=False, float_format='%.6g')


def analyze_failure_causes(data_dir, out):
    """Counts the causes of the failed tasks of Unified. With a free grasp, every candidate of a failed task counts."""
    rows = []
    for robot in ROBOTS:
        path = os.path.join(data_dir, f'failure_causes_full_sequence_{robot}.csv')
        if not os.path.exists(path):
            continue
        df = pd.read_csv(path, keep_default_na=False)
        assert (df['failure'] != 'waypoint_check').eq((df['joints_beyond_limits'] + df['colliding_links']) == '').all()
        parts = [df['joints_beyond_limits'].where(df['joints_beyond_limits'] == '', 'limit: ' + df['joints_beyond_limits']),
                 df['colliding_links'].where(df['colliding_links'] == '', 'collision: ' + df['colliding_links'])]
        df['cause'] = [' + '.join(c for c in causes if c) for causes in zip(*parts)]
        for method, d in df.groupby('method', sort=False):
            counts = d.groupby(['phase', 'failure', 'cause']).agg(candidates=('task', 'size'), tasks=('task', 'nunique'))
            for (phase, failure, cause), c in counts.sort_values('candidates', ascending=False).iterrows():
                rows.append({'robot': robot, 'method': method, 'failed_tasks': d['task'].nunique(), 'failed_candidates': len(d),
                             'phase': phase, 'failure': failure, 'cause': cause, 'candidates': c['candidates'],
                             'tasks': c['tasks']})
    if rows:
        path = os.path.join(out, 'failure_causes_summary.csv')
        pd.DataFrame(rows).to_csv(path, index=False)
        print(f'Wrote {path}')


# ---------------------------------------- Arrival ----------------------------------------
OUTCOMES = {'approach_failed': ('Approach failed', '#c3c8ce', 'black'),  # Label, color, color of the text on it
            'arrived_infeasible': ('Arrived, but task infeasible from there', '#f47230', 'black'),
            'succeeded': ('Succeeded', '#257de0', 'white')}
TYPES = ['rotation', 'translation', 'screw']


def load_failure_causes(data_dir):
    parts = [pd.read_csv(path, keep_default_na=False).assign(robot=robot) for robot in ROBOTS
             for path in [os.path.join(data_dir, f'failure_causes_full_sequence_{robot}.csv')] if os.path.exists(path)]
    return pd.concat(parts, ignore_index=True).rename(columns={'task': 'query'}) if parts else None


def arrival_outcomes(df, causes):
    """One row per robot, method, approach planner and task: outcome, and the failure of the post-grasp motion if it arrived.
    With a free grasp, a failed task counts as arrived if the approach of any candidate succeeded."""
    keys = ['robot', 'method', 'approach_planner', 'affordance', 'query']
    phases = df.pivot(index=keys, columns='phase', values=['success', 'failure'])
    d = pd.DataFrame({'approach': phases['success']['approach'].astype(bool), 'succeeded': phases['success']['full'].astype(bool),
                      'failure': phases['failure']['post_grasp']}).reset_index()
    free = d['method'] == FREE_GRASP
    if free.any():
        c = causes[(causes['method'] == FREE_GRASP) & (causes['phase'] == 'post_grasp')]
        reasons = c.groupby(['robot', 'query'])['failure'].agg(lambda f: '+'.join(sorted(set(f)))).to_dict()
        for i in d.index[free & ~d['succeeded']]:
            assert not d.at[i, 'approach']
            reason = reasons.get((d.at[i, 'robot'], d.at[i, 'query']))
            d.at[i, 'approach'], d.at[i, 'failure'] = reason is not None, reason or 'not_attempted'
    d['outcome'] = 'approach_failed'
    d.loc[d['approach'], 'outcome'] = 'arrived_infeasible'
    d.loc[d['succeeded'], 'outcome'] = 'succeeded'
    assert d.loc[d['succeeded'], 'approach'].all()
    d['approach_planner'] = d['approach_planner'].map(base_name)
    return d


def arrival_groups(d):
    """(label, results, whether these are the rotation and screw tasks only) of every method of one robot, in table order"""
    def get(method, planner='CCA'):
        return d[(d['method'] == method) & (d['approach_planner'] == planner)]

    groups = [(UNIFIED + ', fixed grasp', get(UNIFIED), False)]
    for method, solver in ((PROJECTION, 'projection'), (LC_IK, 'LC-IK')):
        groups += [(f'MoveIt ({name(p)}) + CCA ({solver})', get(method, p), False) for p in SAMPLING + CARTESIAN
                   if len(get(method, p))]
    free, fixed = get(FREE_GRASP), get(UNIFIED)
    if len(free):
        groups += [(UNIFIED + ', fixed grasp', fixed[fixed['query'].isin(free['query'])], True),
                   (UNIFIED + ', free grasp', free, True)]
    return groups


def analyze_arrival(df, causes, out):
    d = arrival_outcomes(df, causes)
    sections, type_sections, joint_sections, summary, breakdown, panels = [], [], [], [], [], {}
    for robot, r in [(k, d[d['robot'] == k]) for k in ROBOTS if k in set(d['robot'])]:
        rows, type_rows, joint_rows = [], [], []
        groups = panels[robot] = arrival_groups(r)
        for label, g, subset in groups:
            n, counts = len(g), {o: int((g['outcome'] == o).sum()) for o in OUTCOMES}
            arrived, infeasible = n - counts['approach_failed'], counts['arrived_infeasible']
            assert sum(counts.values()) == n and g['query'].is_unique
            shown = label + (' (rot., screw)' if subset else '')
            cells = [f'{counts[o]} ({100 * counts[o] / n:.1f})' for o in OUTCOMES]
            rows.append([shown, str(n)] + cells[:2] + [rate(infeasible, arrived)] + cells[2:])
            lo, hi = wilson(infeasible, arrived)
            keys = {'robot': robot, 'method': label, 'tasks': 'rotation+screw' if subset else 'all'}
            summary.append({**keys, 'n': n, **counts, **{f'{o}_percent': 100 * k / n for o, k in counts.items()},
                            'successful_approaches': arrived, 'infeasible_percent_of_approaches': 100 * infeasible / arrived,
                            'ci_lo': 100 * lo, 'ci_hi': 100 * hi})
            type_cells, failed = [], g[g['outcome'] == 'arrived_infeasible']
            for t in TYPES:
                a, f = g[g['approach'] & (g['affordance'] == t)], failed[failed['affordance'] == t]
                type_cells.append('--' if len(a) == 0 else f'{len(f)} / {len(a)} ({100 * len(f) / len(a):.1f})')
                for failure, k in f['failure'].value_counts().items():
                    breakdown.append({**keys, 'affordance': t, 'successful_approaches': len(a), 'by': 'failure',
                                      'cause': failure, 'tasks': k})
            reasons = failed['failure'].str
            type_rows.append([shown] + type_cells + [str(int(reasons.contains('waypoint_check').sum())),
                                                     str(int(reasons.contains('no_path').sum()))])
            if UNIFIED not in label or (subset and 'fixed' in label):
                continue
            # By joint. With a free grasp a task counts once for every cause among the candidates that arrived.
            method = FREE_GRASP if 'free' in label else UNIFIED
            c = causes[(causes['robot'] == robot) & (causes['method'] == method) & (causes['phase'] == 'post_grasp')].copy()
            assert set(c['query']) == set(failed['query'])
            c['cause'] = [' + '.join(filter(None, [j, l and 'collision ' + l])) or f.replace('_', ' ')
                          for j, l, f in zip(c['joints_beyond_limits'], c['colliding_links'], c['failure'])]
            for cause in c.groupby('cause')['query'].nunique().sort_values(ascending=False, kind='stable').index:
                by_type = {t: c[(c['cause'] == cause) & (c['affordance'] == t)]['query'].nunique() for t in TYPES}
                joint_rows.append([label, cause.replace('_', '\\_')] + [
                    '--' if method == FREE_GRASP and t == 'translation' else str(k) for t, k in by_type.items()]
                    + [str(sum(by_type.values()))])
                breakdown += [{**keys, 'affordance': t, 'successful_approaches': int((g['approach'] & (g['affordance'] == t)).sum()),
                               'by': 'joint', 'cause': cause, 'tasks': k} for t, k in by_type.items() if k]
        sections.append((ROBOTS[robot], rows))
        type_sections.append((ROBOTS[robot], type_rows))
        joint_sections.append((ROBOTS[robot], joint_rows))

    guarantee = ('Every task is feasible from at least one configuration at its grasp (checked when the tasks were sampled, with '
                 'either solver), so a task that failed after the arrival means an arrival in a non-affordative configuration.')
    free_note = ('With a free grasp, a failed task counts as arrived if the approach to any of the 15 candidates succeeded; '
                 'it was run on the rotation and screw tasks only, for which the fixed grasp is repeated.')
    write_table(os.path.join(out, 'table_arrival.tex'),
                f'Where full-sequence tasks fail, as the number of tasks (\\% of all tasks). {guarantee} The share of '
                f'successful approaches has its 95\\% Wilson interval. {free_note}', 'tab:arrival',
                ['Method', 'Tasks', 'Approach failed', 'Arrived, infeasible', '\\% of successful approaches', 'Succeeded'], sections)
    write_table(os.path.join(out, 'table_arrival_breakdown.tex'),
                'Arrivals from which the task was infeasible, by affordance type, as their number out of the successful approaches '
                '(\\%), and by cause: a waypoint beyond the joint limits or in collision, or no complete path. With a free grasp, '
                'a task can have both causes, for different candidates.', 'tab:arrival_breakdown',
                ['Method', 'Rotation', 'Translation', 'Screw', 'Waypoint check', 'No complete path'], type_sections)
    write_table(os.path.join(out, 'table_arrival_joints.tex'),
                'Arrivals of Unified from which the task was infeasible, by the joint beyond its limit at the first invalid '
                'waypoint, in tasks. With a free grasp, a task counts once for every cause among the candidates that arrived, so the rows '
                'can add up to more than the number of tasks. Not recorded for MoveIt + CCA.', 'tab:arrival_joints',
                ['Method', 'Cause', 'Rotation', 'Translation', 'Screw', 'All'], joint_sections)
    pd.DataFrame(summary).to_csv(os.path.join(out, 'arrival_summary.csv'), index=False, float_format='%.6g')
    pd.DataFrame(breakdown).to_csv(os.path.join(out, 'arrival_breakdown.csv'), index=False)
    plot_arrival(panels, os.path.join(out, 'fig_arrival'))


def plot_arrival(panels, path):
    """One bar per method, split by outcome, one panel per robot. The numbers on the bars are tasks."""
    fig, axes = plt.subplots(1, len(panels), figsize=(7.16, 4.6), sharey=True, squeeze=False)
    # Robots can have fewer planners than others
    all_groups = [(label, subset) for label, _, subset in max(panels.values(), key=len)]
    assert all((label, subset) in all_groups for groups in panels.values() for label, _, subset in groups)
    for ax, (robot, groups) in zip(axes[0], panels.items()):
        positions, y, previous = [], 0.0, None
        results = {(label, subset): g for label, g, subset in groups}
        for label, subset in all_groups:
            block = (subset, label.rsplit('(', 1)[-1] if 'MoveIt' in label else UNIFIED)
            y += 1.0 if previous in (None, block) else 1.55
            previous = block
            positions.append(y)
            left = 0.0
            if (label, subset) not in results:
                ax.text(1, y, 'not run', va='center', color='#59626d', fontsize=7)
                continue
            g = results[label, subset]
            for outcome, (_, color, text_color) in OUTCOMES.items():
                k = int((g['outcome'] == outcome).sum())
                width = 100 * k / len(g)
                ax.barh(y, width, left=left, height=0.74, color=color, edgecolor='white', linewidth=1.0)
                if width >= 2.5 * max(2, len(panels)):  # Wide enough for the number
                    ax.text(left + width / 2, y, str(k), ha='center', va='center', color=text_color, fontsize=7)
                left += width
        labels = [label.replace('MoveIt (', '').replace(') + CCA (', ' + CCA (') + (' †' if subset else '')
                  for label, subset in all_groups]
        ax.set_yticks(positions, labels)
        ax.set_ylim(positions[-1] + 0.6, positions[0] - 0.6)
        ax.set_xlim(0, 100)
        ax.grid(False)
        ax.set_facecolor('white')
        ax.tick_params(axis='y', length=0)
        ax.spines['left'].set_visible(False)
        ax.set_title(ROBOTS[robot], fontsize=8.5, loc='left')
        ax.set_xlabel('Tasks (%)')
    handles = [matplotlib.patches.Patch(color=color, label=label) for label, color, _ in OUTCOMES.values()]
    fig.legend(handles=handles, loc='upper center', ncols=3, frameon=False, fontsize=8, bbox_to_anchor=(0.5, 1.0))
    n_all, n_subset = len(groups[0][1]), len(groups[-1][1])
    fig.text(0.01, 0.005, f'Numbers on the bars are tasks, {n_all} per method. † The {n_subset} rotation and screw tasks only.',
             fontsize=7)
    fig.tight_layout(rect=(0, 0.02, 1, 0.955))
    for ext in ('pdf', 'png'):
        save_figure(fig, f'{path}.{ext}')
    plt.close(fig)
    print(f'Wrote {path}.png')


# ---------------------------------------- Waypoints and the joint jump rule ----------------------------------------
def analyze_paths(experiments, out):
    """experiments: name -> results with the columns robot, method, planner and phase"""
    rule, waypoints = [], []
    for experiment, df in experiments.items():
        for (robot, method, planner, phase), g in df.groupby(['robot', 'method', 'planner', 'phase'], sort=False):
            keys = {'experiment': experiment, 'robot': robot, 'method': method, 'planner': planner, 'phase': phase}
            own = g[g['raw_points'].notna()]  # Complete paths
            if phase != 'full':
                waypoints.append({**keys, 'paths': len(own), 'raw_points': own['raw_points'].median(),
                                  'raw_median_ee_step': own['raw_median_ee_step'].median(),
                                  'check_ms': own.loc[own['check_ms'] > 0, 'check_ms'].median(),
                                  'check_ms_max': own['check_ms'].max()})
            if not jump_rule_applies(planner, phase):
                continue
            row = {**keys, 'queries': len(g), 'paths': len(own), 'steps_above_threshold':
                   int((own['max_joint_step'] > MAX_JOINT_STEP).sum()), 'rejected_by_rule': int((g['failure'] == 'joint_jump').sum()),
                   'largest_accepted_step': g.loc[g['success'], 'max_joint_step'].max()}
            if phase != 'post_grasp':  # Its number of attempts depends on the threshold
                assert (successes_at(g, MAX_JOINT_STEP) == g['success']).all(), keys
                # With a free grasp the rule decides which candidate is chosen, so the results do not tell for other thresholds
                for threshold in (MAX_JOINT_STEP,) if method == FREE_GRASP else (0.5, MAX_JOINT_STEP, 2.0):
                    k = int(successes_at(g, threshold).sum())
                    lo, hi = wilson(k, len(g))
                    row.update({f'success_rate_{threshold:g}': k / len(g), f'ci_lo_{threshold:g}': lo, f'ci_hi_{threshold:g}': hi})
            rule.append(row)
    for rows, name in ((rule, 'path_rule_summary'), (waypoints, 'waypoint_summary')):
        pd.DataFrame(rows).to_csv(os.path.join(out, name + '.csv'), index=False, float_format='%.6g')
        print(f'Wrote {os.path.join(out, name)}.csv')


def analyze_time_breakdown(pose_goals, full_sequence, out):
    """Median planning time, time of the waypoint check, and time without it, for the methods that have a separate check.
    On the queries every method of the experiment solved. Full sequences: both phases together, without the free grasp."""
    frames = []
    if pose_goals is not None:
        frames.append(('pose_goal', pose_goals.assign(method=pose_goals['planner'])))
    if full_sequence is not None:
        d = full_sequence[(full_sequence['phase'] == 'full') & (full_sequence['method'] != FREE_GRASP)]
        frames.append(('full_sequence', d.assign(method=d['method'] + ' ' + d['approach_planner'])))
    rows = []
    for experiment, df in frames:
        for robot, d in df.groupby('robot', sort=False):
            common = solved_by_all(d, 'method')
            for method in ('CCA_ROT', 'LIN', f'{UNIFIED} CCA', f'{PROJECTION} LIN', f'{LC_IK} LIN'):
                g = d[(d['method'] == method) & d['query'].isin(common)]
                if len(g):
                    rows.append({'experiment': experiment, 'robot': robot, 'method': method, 'queries': len(g),
                                 'time_ms': g['time_ms'].median(), 'check_ms': g['check_ms'].median(),
                                 'time_without_check_ms': (g['time_ms'] - g['check_ms']).median()})
    path = os.path.join(out, 'planning_time_breakdown.csv')
    pd.DataFrame(rows).to_csv(path, index=False, float_format='%.6g')
    print(f'Wrote {path}')


def analyze_body_motion(pose_goals, full_sequence, out):
    """For the robots with a mobile body, the distances of the arm joints and of the body, on the queries every method solved"""
    columns, sections = ['joint_dist', *BODY_METRICS.values(), 'ee_pos_dist', 'ee_rot_dist'], []
    for robot in [r for r in MOBILE_ROBOTS if r in ROBOTS]:
        for title, df in (('goals', pose_goals), ('full-sequence tasks', full_sequence)):
            if df is None or robot not in set(df['robot']):
                continue
            d = df[df['robot'] == robot]
            if title == 'goals':
                d = d.assign(label=d['planner'].map(base_name).replace('CCA_ROT', CCA).map(name))
            else:
                solver = d['method'].map({PROJECTION: 'projection', LC_IK: 'LC-IK'})
                d = d.assign(label=('MoveIt (' + d['approach_planner'].map(base_name).map(name) + ') + CCA (' + solver + ')').fillna(UNIFIED))
                d = d[(d['phase'] == 'full') & (d['method'] != FREE_GRASP)]
            common = solved_by_all(d, 'label')
            c = d[d['query'].isin(common)]
            rows = [[label] + [median_iqr(g[m]) for m in columns] for label, g in c.groupby('label', sort=False)]
            sections.append((f'{ROBOTS[robot]}: {len(common)} {title} solved by all', rows))
    if sections:
        write_table(os.path.join(out, 'table_body_motion.tex'),
                    'Motion of the arm and of the body, each along the whole path: distance of the six arm joints, distance that the body '
                    'moves on the ground, and how much it turns. Medians [IQR] over the queries that every method solved.',
                    'tab:body_motion', ['Method', 'Arm joint dist. (rad)', 'Body transl. (m)', 'Body rot. (rad)', 'EE pos. dist. (m)',
                                        'EE rot. dist. (rad)'], sections)


def analyze(data_dir, out, robots):
    """Makes all outputs of the main runs"""
    os.makedirs(out, exist_ok=True)
    pose_goals, full_sequence = load_pose_goals(data_dir, 'pose_goal'), load_full_sequence(data_dir)
    gamma = load_pose_goals(data_dir, 'gamma')
    experiments = {name: df.assign(method=df['planner'], phase='approach')
                   for name, df in (('pose_goal', pose_goals), ('gamma', gamma)) if df is not None}
    if full_sequence is not None:
        experiments['full_sequence'] = full_sequence.assign(planner=full_sequence['approach_planner'], raw_median_ee_step=math.nan)
    if experiments:
        analyze_paths(experiments, out)
        analyze_time_breakdown(pose_goals, full_sequence, out)
    analyze_body_motion(pose_goals, full_sequence, out)
    hybrids = []
    if pose_goals is not None:
        hybrids += analyze_pose_goals(pose_goals, out)
    if full_sequence is not None:
        causes = load_failure_causes(data_dir)
        missing = set(full_sequence['robot']) - set([] if causes is None else causes['robot'])
        if missing:
            raise FileNotFoundError(f'No failure_causes_full_sequence_<robot>.csv in {data_dir} for: {", ".join(sorted(missing))}')
        free = full_sequence['method'] == FREE_GRASP
        if free.any():
            tasks = full_sequence[free][['robot', 'query']].drop_duplicates()
            analyze_free_grasp(full_sequence.merge(tasks, on=['robot', 'query']), out)
        analyze_arrival(full_sequence, causes, out)
        hybrids += analyze_full_sequence(full_sequence[~free].copy(), full_sequence[free], out)
        analyze_failure_causes(data_dir, out)
    if hybrids:
        write_hybrid(hybrids, out)
    if gamma is not None:
        subprocess.run([sys.executable, os.path.join(HERE, 'approach_gamma', 'plot_approach_gamma_sensitivity.py'), data_dir,
                        out, '--robots', *robots], check=True)
    for experiment, found in (('pose_goal', pose_goals is not None), ('full_sequence', full_sequence is not None),
                              ('gamma', gamma is not None)):
        if not found:
            print(f'No {experiment} CSVs in {data_dir}')


def analyze_unrestricted(data_dir, out):
    """Makes the outputs of the pose goals without start and goal criteria"""
    pose_goals = load_pose_goals(data_dir, 'pose_goal_unrestricted')
    if pose_goals is None:
        print(f'No pose_goal_unrestricted CSVs in {data_dir}')
        return
    os.makedirs(out, exist_ok=True)
    analyze_paths({'pose_goal': pose_goals.assign(method=pose_goals['planner'], phase='approach')}, out)
    analyze_time_breakdown(pose_goals, None, out)
    analyze_pose_goals(pose_goals, out, unrestricted=True)


# ---------------------------------------- Real-robot tasks ----------------------------------------
# Table I of the draft: projection solver, mean and standard deviation over 20 trials (ms)
DRAFT_TIMES = {'Closing door': (7.5, 0.7), 'Opening cabinet': (24.9, 1.7), 'Closing drawer': (10.7, 1.1), 'Opening drawer': (34.5, 2.3),
               'Turning valve': (4.6, 0.3)}


def analyze_real_tasks(data_dir, out):
    """Planning times of the real-robot tasks with LC-IK, and how far its paths are from those of the projection solver. Both are from
    exp_planning_times of cca_approach_demo, at the settings of the draft."""
    times_path, paths_path = (os.path.join(data_dir, f'real_tasks_{name}.csv') for name in ('times', 'paths'))
    if not (os.path.exists(times_path) and os.path.exists(paths_path)):
        print(f'No real_tasks CSVs in {data_dir}')
        return
    times, paths = pd.read_csv(times_path), pd.read_csv(paths_path)
    times['ms'] = 1000.0 * times['planning_time']
    joints = list(paths.columns[3:])
    rows, summary, comparison, notes = [], [], [], []
    for task, (draft_mean, draft_std) in DRAFT_TIMES.items():
        for solver in ('loop_closure', 'projection'):
            t = times[(times['task'] == task) & (times['solver'] == solver)]
            if t['success'].nunique() != 1:
                raise ValueError(f'The trials of {task} differ')
            solved, ms = bool(t['success'].iloc[0]), t['ms']
            summary.append({'task': task, 'solver': solver, 'trials': len(t), 'solved': int(t['success'].sum()), 'time_ms_mean': ms.mean(),
                            'time_ms_std': ms.std(), 'time_ms_median': ms.median(), 'approach_waypoints': t['approach_waypoints'].iloc[0],
                            'post_grasp_waypoints': t['post_grasp_waypoints'].iloc[0], 'draft_ms_mean': draft_mean,
                            'draft_ms_std': draft_std})
            if solver == 'loop_closure':
                cells = [f'{ms.mean():.2f} $\\pm$ {ms.std():.2f}', f'{ms.median():.2f}']
                if not solved:
                    notes.append(f'{task}: the path exceeds a joint limit in every trial; finding it took {cells[0]}~ms.')
                rows.append([task, f'{draft_mean:.1f} $\\pm$ {draft_std:.1f}'] + (cells if solved else ['--', '--']))
        # Largest difference of any joint at the same waypoint
        p, l = (paths[(paths['task'] == task) & (paths['solver'] == solver)].set_index('waypoint')[joints]
                for solver in ('projection', 'loop_closure'))
        row, nof_approach = {'task': task, 'projection_waypoints': len(p), 'loop_closure_waypoints': len(l)}, t['approach_waypoints'].iloc[0]
        difference = (p - l).abs().dropna()
        for phase, d in (('', difference), ('approach_', difference[difference.index < nof_approach]),
                         ('post_grasp_', difference[difference.index >= nof_approach])):
            waypoint = d.max(axis=1).idxmax()
            row.update({f'{phase}max_difference_rad': d.max().max(), f'{phase}joint': d.loc[waypoint].idxmax(), f'{phase}waypoint': waypoint})
        comparison.append(row)
    pd.DataFrame(summary).to_csv(os.path.join(out, 'real_tasks_summary.csv'), index=False, float_format='%.6g')
    pd.DataFrame(comparison).to_csv(os.path.join(out, 'real_tasks_path_comparison.csv'), index=False, float_format='%.6g')
    caption = (f'Planning time of the real-robot tasks over {summary[0]["trials"]} trials: mean $\\pm$ standard deviation, and median. '
               'Arm-only planning of the approach and the post-grasp motion, including the check of joint limits and collisions at each waypoint. '
               + ' '.join(notes))
    lines = ['% Generated by analyze_results.py. Needs booktabs.', r'\begin{table}[t]', r'\centering', rf'\caption{{{caption}}}',
             r'\label{tab:real_tasks}', r'\begin{tabular}{lccc}', r'\toprule',
             r'& Draft (ms) & \multicolumn{2}{c}{LC-IK (ms)} \\', r'\cmidrule(lr){2-2} \cmidrule(lr){3-4}',
             r'Task & Mean $\pm$ std & Mean $\pm$ std & Median \\', r'\midrule'] + [' & '.join(r) + r' \\' for r in rows] + [
             r'\bottomrule', r'\end{tabular}', r'\end{table}', '']
    path = os.path.join(out, 'table_real_tasks.tex')
    with open(path, 'w') as f:
        f.write('\n'.join(lines))
    print(f'Wrote {path}')


# ---------------------------------------- End-effector paths ----------------------------------------
PATH_COLORS = {'CCA_ROT': '#d62728', FALLBACK: '#5a6472'}
PATH_PERCENTILE = 0.75  # Of the ratio of the joint distances, RRTConnect / CCA


def analyze_ee_paths(pose_goals, data_dir, out):
    """End-effector paths of CCA and RRTConnect on a Spot arm goal near the 75th percentile of the ratio of their joint distances in E1.
    RRTConnect is random, so its recorded trajectory can differ from the one in the metrics if the recording is from another run.
    The goal must be near the percentile in both: it has the smallest larger deviation of the two, as a factor."""
    path = os.path.join(data_dir, 'trajectories_pose_goal_spot.csv')
    if pose_goals is None or 'spot' not in set(pose_goals['robot']) or not os.path.exists(path):
        print(f'No trajectories or pose goals of the Spot arm in {data_dir}')
        return
    trajectories = pd.read_csv(path)
    joints = [c for c in trajectories.columns if c.startswith('arm0_')]
    planners = pose_goals['planner'].map(base_name).replace(CCA, 'CCA_ROT')
    d = pose_goals[(pose_goals['robot'] == 'spot') & planners.isin(list(PATH_COLORS))].assign(planner=planners)
    metrics = d.pivot(index='query', columns='planner', values='joint_dist').dropna()
    steps = trajectories.groupby(['pose_index', 'planner'])[joints].diff()
    recorded = (steps ** 2).sum(axis=1).pow(0.5).groupby([trajectories['pose_index'], trajectories['planner']]).sum().unstack()
    both = metrics.join(recorded.dropna(), rsuffix='_recorded', how='inner')
    ratio, recorded_ratio = both[FALLBACK] / both['CCA_ROT'], both[FALLBACK + '_recorded'] / both['CCA_ROT_recorded']
    target = ratio.quantile(PATH_PERCENTILE)
    deviation = pd.concat([(r / target).map(math.log).abs() for r in (ratio, recorded_ratio)], axis=1).max(axis=1)
    query = deviation.idxmin()
    positions = {p: trajectories[(trajectories['pose_index'] == query) & (trajectories['planner'] == p)][['ee_x', 'ee_y', 'ee_z']].to_numpy()
                 for p in PATH_COLORS}
    lengths = {p: np.linalg.norm(np.diff(x, axis=0), axis=1).sum() for p, x in positions.items()}
    pd.DataFrame([{'query': query, 'goals_solved_by_both': len(both), 'ratio_p75': target, 'ratio': ratio[query],
                   'recorded_ratio': recorded_ratio[query], 'ratio_median': ratio.median(), 'ratio_percentile': 100 * (ratio <= ratio[query]).mean(),
                   'cca_joint_dist': both.loc[query, 'CCA_ROT_recorded'],
                   'rrtconnect_joint_dist': both.loc[query, FALLBACK + '_recorded'], 'cca_ee_path': lengths['CCA_ROT'],
                   'rrtconnect_ee_path': lengths[FALLBACK]}]).to_csv(
        os.path.join(out, 'ee_paths_summary.csv'), index=False, float_format='%.6g')

    # Equal scales on all axes. Seen from the side from which the paths are spread out the most.
    points = np.vstack(list(positions.values()))
    lo, hi = points.min(axis=0) - 0.05, points.max(axis=0) + 0.05
    centered = points - points.mean(axis=0)
    azimuth = max(range(-180, 180, 15), key=lambda a: round(np.ptp(centered @ [-math.sin(math.radians(a)), math.cos(math.radians(a)), 0]), 6))
    fig = plt.figure(figsize=(3.5, 3.3))
    ax = fig.add_subplot(projection='3d', computed_zorder=False)
    ax.set_box_aspect(hi - lo, zoom=0.86)
    ax.set_facecolor('white')
    ax.view_init(elev=22, azim=azimuth)
    for planner, label, style, width in ((FALLBACK, f'MoveIt ({FALLBACK})', (0, (4, 1.2)), 1.8), ('CCA_ROT', CCA, '-', 2.0)):
        x = positions[planner]
        ax.plot(x[:, 0], x[:, 1], lo[2], color='#c3c8ce', linewidth=1.0, zorder=1)  # On the floor, to show the depth
        ax.plot(*x.T, linestyle=style, color=PATH_COLORS[planner], linewidth=width, label=label, zorder=3)
    for point, marker, label in ((positions['CCA_ROT'][0], 'o', 'Start'), (positions['CCA_ROT'][-1], '*', 'Goal')):
        ax.plot(*point.reshape(3, 1), marker, color='black', markersize=6 if marker == 'o' else 10, markeredgecolor='white',
                markeredgewidth=0.7, label=label, zorder=4)
    for axis, name_, low, high in ((ax.xaxis, 'x', lo[0], hi[0]), (ax.yaxis, 'y', lo[1], hi[1]), (ax.zaxis, 'z', lo[2], hi[2])):
        getattr(ax, f'set_{name_}lim')(low, high)
        axis.set_major_locator(matplotlib.ticker.MaxNLocator(4, steps=[1, 2, 5, 10]))
        axis.set_pane_color((0.973, 0.976, 0.98, 1.0))
        axis._axinfo['grid'].update(color='#dfe2e6', linewidth=0.6)
        getattr(ax, f'set_{name_}label')(f'{name_} (m)', fontsize=8)
    ax.tick_params(labelsize=7, pad=0)
    handles, labels = ax.get_legend_handles_labels()
    order = [labels.index(k) for k in (CCA, f'MoveIt ({FALLBACK})', 'Start', 'Goal')]
    fig.legend([handles[i] for i in order], [labels[i] for i in order], loc='upper center', ncol=2, frameon=False, fontsize=8)
    for ext in ('pdf', 'png'):
        save_figure(fig, os.path.join(out, f'fig_ee_paths.{ext}'))
    plt.close(fig)
    print(f'Wrote {os.path.join(out, "fig_ee_paths.png")}, goal {query}, ratio {ratio[query]:.2f}')


def main():
    data_dir, out, robots = parse_args('Makes all tables, figures and summaries from the result CSVs')
    analyze(data_dir, out, robots)
    analyze_unrestricted(data_dir, os.path.join(out, 'unrestricted'))
    if 'spot' in ROBOTS:  # Done with the Spot arm
        analyze_real_tasks(data_dir, out)
    analyze_ee_paths(load_pose_goals(data_dir, 'pose_goal'), data_dir, out)


if __name__ == '__main__':
    main()
