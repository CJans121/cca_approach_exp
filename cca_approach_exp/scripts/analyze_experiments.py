#!/usr/bin/env python3
"""Summaries, LaTeX tables and figures for the cca_exp_node experiments (replaces the Excel step).

Reads the long-format CSVs written by cca_exp_node:
    pose_goal_<robot>[_tag].csv      E1: CCA-Approach vs. OMPL and Cartesian planners
    full_sequence_<robot>[_tag].csv  E2: unified vs. MoveIt + CCA post-grasp (projection or LC-IK)
    gamma_<robot>[_tag].csv          E3: CCA-Approach over approach_gamma

Conventions (state them in the paper):
  * Success rates are over all queries, with 95% Wilson intervals.
  * Path metrics and times are compared on queries that every included method solved ("common success"), reported as
    median [25th, 75th percentile]. Methods below --min-success are left out of the common set; their metrics are
    reported over their own successes (column metrics_over in the summary CSVs).
  * Paired success comparisons (same queries) use an exact McNemar test.

Usage:
    analyze_experiments.py --results /tmp/cca_exp_results --out /tmp/cca_exp_results/analysis
"""
import argparse
import glob
import math
import os
import re

import matplotlib
import matplotlib.ticker

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

METRICS = ["time_ms", "joint_dist", "ee_pos_dist", "ee_rot_dist"]
METRIC_LABELS = {
    "time_ms": "Time (ms)",
    "joint_dist": "Joint dist. (rad)",
    "ee_pos_dist": "EE pos. dist. (m)",
    "ee_rot_dist": "EE rot. dist. (rad)",
}
ROBOT_NAMES = {"spot_arm": "Spot arm", "kinova_gen3": "Kinova Gen3"}
METHOD_NAMES = {
    "cca_approach": "CCA-Approach",
    "unified": "Unified",
    "moveit_cca_projection": "MoveIt + CCA",
    "moveit_lc_ik": "MoveIt + LC-IK",
}
FAILURES = ["plan_failed", "path_incomplete", "ik_nonconvergence", "planner_exception", "joint_limit",
            "self_collision"]

# Same theme as the paper figures
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 8.5, "axes.labelweight": "bold", "axes.titleweight": "bold",
    "axes.facecolor": "#f8f9fa", "axes.edgecolor": "#3a3a3a", "axes.grid": True, "grid.color": "#dfe2e6",
    "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "legend.frameon": False, "pdf.fonttype": 42, "ps.fonttype": 42, "savefig.dpi": 300,
})
BLUE, ORANGE, GREY = "#4a90c1", "#fc963d", "#8a9099"
DOUBLE = 7.16


# ---------------------------------------------------------------------------------------------------------------
# Statistics
# ---------------------------------------------------------------------------------------------------------------
def wilson(k, n, z=1.96):
    if n == 0:
        return float("nan"), float("nan")
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def mcnemar_exact(a_success, b_success):
    """Two-sided exact McNemar p-value for paired binary outcomes; returns (b, c, p)."""
    a = np.asarray(a_success, bool)
    b = np.asarray(b_success, bool)
    n01 = int(np.sum(a & ~b))  # a succeeds, b fails
    n10 = int(np.sum(~a & b))
    n = n01 + n10
    if n == 0:
        return n01, n10, 1.0
    k = min(n01, n10)
    p = 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return n01, n10, min(1.0, p)


def med_iqr(x):
    x = pd.Series(x).dropna()
    if x.empty:
        return float("nan"), float("nan"), float("nan")
    return x.median(), x.quantile(0.25), x.quantile(0.75)


def num(v, digits=3):
    """Compact number without scientific notation: integers from 1000 up, otherwise `digits` significant figures."""
    if abs(v) >= 1000:
        return f"{v:,.0f}"
    if v == 0:
        return "0"
    decimals = max(0, digits - 1 - int(math.floor(math.log10(abs(v)))))
    return f"{v:.{decimals}f}"


def fmt_med(x, digits=3):
    m, lo, hi = med_iqr(x)
    if math.isnan(m):
        return "--"
    return f"{num(m, digits)} [{num(lo, digits)}, {num(hi, digits)}]"


# ---------------------------------------------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------------------------------------------
def load(results_dir, experiment):
    files = sorted(glob.glob(os.path.join(results_dir, f"{experiment}_*.csv")))
    if not files:
        return None
    df = pd.concat([pd.read_csv(f) for f in files], ignore_index=True)
    df["failure"] = df["failure"].fillna("")
    df["time_ms"] = 1000.0 * df["time_s"]
    if "plan_time_s" in df:  # planner call only (time_ms adds the shared validation); summary CSVs only
        df["plan_time_ms"] = 1000.0 * df["plan_time_s"]
    df["label"] = df.apply(label, axis=1)
    return df


def label(row):
    m = METHOD_NAMES.get(row["method"], row["method"])
    if row["method"] in ("cca_approach", "unified"):
        return m
    planner = re.sub(r"kConfigDefault$", "", str(row["planner"]))
    if row["method"] == "moveit_cartesian":
        return {"computeCartesianPath": "MoveIt (Cartesian path)", "pilz_LIN": "MoveIt (Pilz LIN)"}.get(
            planner, f"MoveIt ({planner})")
    if row["method"] == "moveit":
        return f"MoveIt ({planner})"
    if row["method"] == "moveit_cca_projection":
        return f"MoveIt ({planner}) + CCA"
    if row["method"] == "moveit_lc_ik":
        return f"MoveIt ({planner}) + LC-IK"
    return f"{m}: {planner}"


def latex_escape(s):
    return str(s).replace("_", r"\_").replace("%", r"\%").replace("&", r"\&")


# ---------------------------------------------------------------------------------------------------------------
# E1: pose goal
# ---------------------------------------------------------------------------------------------------------------
def analyze_pose_goal(df, out, min_success):
    tables = {}
    fig_rows = []
    for robot, d in df.groupby("robot"):
        d = d.assign(qid=d["start"].astype(str) + "_" + d["query"].astype(str))
        rates = d.groupby("label")["success"].agg(["sum", "count"])
        rates["rate"] = rates["sum"] / rates["count"]
        included = rates.index[rates["rate"] >= min_success].tolist()
        wide = d.pivot_table(index="qid", columns="label", values="success", aggfunc="first")
        common = wide.index[wide[included].all(axis=1)] if included else []
        rows = []
        for lab, g in d.groupby("label", sort=False):
            k, n = int(g["success"].sum()), len(g)
            lo, hi = wilson(k, n)
            gc = g[g["qid"].isin(common) & (g["success"] == 1)] if lab in included else g[g["success"] == 1]
            fail = g.loc[g["success"] == 0, "failure"].value_counts()
            rows.append({
                "planner": lab, "success": k / n, "ci_lo": lo, "ci_hi": hi, "n": n,
                "included": lab in included, "metrics_over": "common" if lab in included else "own successes",
                **{m: fmt_med(gc[m]) for m in METRICS},
                **{f"{m}_med": gc[m].median() for m in METRICS},
                **({"plan_time_ms": fmt_med(gc["plan_time_ms"]), "plan_time_ms_med": gc["plan_time_ms"].median()}
                   if "plan_time_ms" in gc else {}),
                **{f"fail_{f}": int(fail.get(f, 0)) for f in FAILURES},
            })
            fig_rows.append({"robot": robot, "method": lab, "rate": k / n, "lo": lo, "hi": hi})
        t = pd.DataFrame(rows)
        t.to_csv(os.path.join(out, f"pose_goal_summary_{robot}.csv"), index=False)
        groups = d.groupby("label")["method"].first()
        t["group"] = t["planner"].map(groups)
        tables[robot] = (t, len(common), d)
        print(f"[E1] {robot}: {len(d['qid'].unique())} queries, common success over {len(included)} planners: "
              f"{len(common)}")
    with open(os.path.join(out, "table_pose_goal.tex"), "w") as f:
        f.write("\n".join(pose_goal_table(tables, min_success)))
    plot_success_bars(pd.DataFrame(fig_rows), out, "fig_pose_goal_success", "CCA-Approach", "Success (%)")


def normalized_cells(d, proposed, baselines):
    """Proposed method's median over the best baseline's, per metric. Each ratio uses only the queries that both the
    proposed method and that baseline solved; the best baseline is the one with the lowest ratio."""
    ok = d[d["success"] == 1]
    p = ok[ok["label"] == proposed].set_index("qid")
    cells = []
    for m in METRICS:
        ratios = []
        for b in baselines:
            q = ok[ok["label"] == b].set_index("qid")
            both = p.index.intersection(q.index)
            if len(both) == 0:
                continue
            bm = q.loc[both, m].median()
            if bm > 0:
                ratios.append(p.loc[both, m].median() / bm)
        cells.append(num(min(ratios), 2) if ratios else "--")
    return cells


def success_cell(r, key="success"):
    return f"{100 * r[key]:.0f} [{100 * r['ci_lo']:.0f}, {100 * r['ci_hi']:.0f}]"


def table_begin(caption, label_, header, ncols):
    return ["% Generated by analyze_experiments.py", "\\begin{table}[t]", "\\centering",
            f"\\caption{{{caption}}}", f"\\label{{{label_}}}", "\\resizebox{\\linewidth}{!}{%",
            "\\begin{tabular}{ll" + "c" * ncols + "}", "\\toprule", header + " \\\\", "\\midrule"]


def pose_goal_table(tables, min_success):
    cols = ["Success (\\%)"] + [METRIC_LABELS[m] for m in METRICS]
    ncol = 2 + len(cols)
    caption = ("Pose-goal planning. Success over all queries with 95\\% Wilson interval; other columns: median "
               "[25th, 75th percentile] over the queries solved by every planner with at least "
               f"{100 * min_success:.0f}\\% success (others: over their own successes; common-success queries: "
               + ", ".join(f"{ROBOT_NAMES.get(r, r)} {n}" for r, (_, n, _) in tables.items())
               + "). Each normalized row divides CCA-Approach's median by the best planner's in that group, using "
               "the queries both solved.")
    lines = table_begin(caption, "tab:pose_goal", "Robot & Planner & " + " & ".join(cols), len(cols))
    group_names = {"moveit": "Sampling-based (OMPL)", "moveit_cartesian": "Cartesian (straight line)"}

    def row(name, r):
        return (f"{name} & {latex_escape(r['planner'])} & {success_cell(r)} & "
                + " & ".join(r[m] for m in METRICS) + " \\\\")

    for i, (robot, (t, _, d)) in enumerate(tables.items()):
        if i:
            lines.append("\\midrule")
        robot_name = ROBOT_NAMES.get(robot, robot)
        cca = t[t["planner"] == "CCA-Approach"]
        if len(cca):
            lines.append(row(robot_name, cca.iloc[0]))
            robot_name = ""
        for group, gname in group_names.items():
            g = t[t["group"] == group].sort_values("planner")
            if g.empty:
                continue
            lines.append(f"{robot_name} & \\multicolumn{{{ncol - 1}}}{{l}}{{\\textit{{{gname}}}}} \\\\")
            robot_name = ""
            for _, r in g.iterrows():
                lines.append(row("", r))
            if len(cca):
                lines.append(" & CCA-Approach (normalized to best) & -- & "
                             + " & ".join(normalized_cells(d, "CCA-Approach", list(g["planner"]))) + " \\\\")
    lines += ["\\bottomrule", "\\end{tabular}}", "\\end{table}", ""]
    return lines


# ---------------------------------------------------------------------------------------------------------------
# E2: full sequence
# ---------------------------------------------------------------------------------------------------------------
def analyze_full_sequence(df, out, min_success, figure_include_lc=False):
    tables = {}
    fig_rows = []
    for robot, d in df.groupby("robot"):
        d = d.assign(qid=d["start"].astype(str) + "_" + d["query"].astype(str))
        full = d[d["phase"] == "full"]
        wide = full.pivot_table(index="qid", columns="label", values="success", aggfunc="first")
        uni = wide["Unified"]
        included = [c for c in wide.columns if wide[c].mean() >= min_success]
        common = wide.index[wide[included].all(axis=1)] if included else []
        order = (["Unified"] + sorted(c for c in wide.columns if c.endswith("+ CCA"))
                 + sorted(c for c in wide.columns if c != "Unified" and not c.endswith("+ CCA")))
        rows = []
        for lab in order:
            g = full[full["label"] == lab]
            k, n = int(g["success"].sum()), len(g)
            lo, hi = wilson(k, n)
            n01, n10, p = mcnemar_exact(uni, wide[lab]) if lab != "Unified" else (0, 0, float("nan"))
            ph = d[(d["label"] == lab)]
            appr = ph[ph["phase"] == "approach"]
            post = ph[(ph["phase"] == "post_grasp") & (ph["failure"] != "not_attempted")]
            gc = g[g["qid"].isin(common) & (g["success"] == 1)] if lab in included else g[g["success"] == 1]
            fail_app = appr.loc[appr["success"] == 0, "failure"].value_counts()
            fail_post = post.loc[post["success"] == 0, "failure"].value_counts()
            rows.append({
                "method": lab, "full_success": k / n, "ci_lo": lo, "ci_hi": hi, "n": n,
                "approach_success": appr["success"].mean(),
                "post_grasp_success_given_approach": post["success"].mean() if len(post) else float("nan"),
                "unified_only": n01, "this_only": n10, "mcnemar_p": p,
                "included": lab in included, "metrics_over": "common" if lab in included else "own successes",
                **{m: fmt_med(gc[m]) for m in METRICS},
                **{f"{m}_med": gc[m].median() for m in METRICS},
                **({"plan_time_ms": fmt_med(gc["plan_time_ms"]), "plan_time_ms_med": gc["plan_time_ms"].median()}
                   if "plan_time_ms" in gc else {}),
                **{f"approach_fail_{f}": int(fail_app.get(f, 0)) for f in FAILURES},
                **{f"post_fail_{f}": int(fail_post.get(f, 0)) for f in FAILURES},
            })
            fig_rows.append({"robot": robot, "method": lab, "rate": k / n, "lo": lo, "hi": hi})
        t = pd.DataFrame(rows)
        t.to_csv(os.path.join(out, f"full_sequence_summary_{robot}.csv"), index=False)
        print(f"[E2] {robot}: {len(wide)} tasks, common full-sequence success over {len(included)} methods: "
              f"{len(common)}")
        tables[robot] = (t, len(common), full)
    with open(os.path.join(out, "table_full_sequence.tex"), "w") as f:
        f.write("\n".join(full_sequence_table(tables, min_success)))
    fr = pd.DataFrame(fig_rows)
    if not figure_include_lc:  # the LC-IK ablation stays in the table and summary CSVs
        fr = fr[~fr["method"].str.endswith("+ LC-IK")]
    plot_success_bars(fr, out, "fig_full_sequence_success", "Unified", "Full-sequence success (%)")


def full_sequence_table(tables, min_success):
    caption = ("Full-sequence planning. Full: success of both phases on the same task, over all tasks (95\\% Wilson "
               "interval); Approach: approach success; Post-grasp: post-grasp success when the approach succeeded; "
               "$p$: exact McNemar test against Unified. Other columns: median [25th, 75th percentile] over the tasks "
               f"solved by every method with at least {100 * min_success:.0f}\\% full success (others: over their own "
               "successes; common-success tasks: "
               + ", ".join(f"{ROBOT_NAMES.get(r, r)} {n}" for r, (_, n, _) in tables.items())
               + "). MoveIt + LC-IK replaces the post-grasp solver of MoveIt + CCA with LC-IK (ablation). The "
               "normalized row divides Unified's median by the best MoveIt + CCA median, using the tasks both "
               "solved.")
    header = ("Robot & Method & Full (\\%) & Approach (\\%) & Post-grasp (\\%) & $p$ & "
              + " & ".join(METRIC_LABELS[m] for m in METRICS))
    lines = table_begin(caption, "tab:full_sequence", header, 4 + len(METRICS))
    for i, (robot, (t, _, d)) in enumerate(tables.items()):
        if i:
            lines.append("\\midrule")
        d = d.assign(qid=d["start"].astype(str) + "_" + d["query"].astype(str))
        for j, (_, r) in enumerate(t.iterrows()):
            name = ROBOT_NAMES.get(robot, robot) if j == 0 else ""
            p = "--" if math.isnan(r["mcnemar_p"]) else (
                f"{r['mcnemar_p']:.2g}" if r["mcnemar_p"] >= 1e-3 else "$<$0.001")
            post = "--" if math.isnan(r["post_grasp_success_given_approach"]) else \
                f"{100 * r['post_grasp_success_given_approach']:.0f}"
            lines.append(f"{name} & {latex_escape(r['method'])} & {success_cell(r, 'full_success')} & "
                         f"{100 * r['approach_success']:.0f} & {post} & {p} & "
                         + " & ".join(r[m] for m in METRICS) + " \\\\")
        base = [m for m in t["method"] if m.endswith("+ CCA")]
        if (t["method"] == "Unified").any() and base:
            lines.append(" & Unified (normalized to best baseline) & -- & -- & -- & -- & "
                         + " & ".join(normalized_cells(d, "Unified", base)) + " \\\\")
    lines += ["\\bottomrule", "\\end{tabular}}", "\\end{table}", ""]
    return lines


def plot_success_bars(fr, out, name, highlight, xlabel):
    """Success rate with 95% Wilson intervals, one panel per robot; the proposed method on top, in orange."""
    robots = list(fr["robot"].unique())
    n_bars = fr.groupby("robot").size().max()
    fig, axes = plt.subplots(1, len(robots), figsize=(DOUBLE, 0.9 + 0.26 * n_bars), sharex=True, squeeze=False)
    for ax, robot in zip(axes[0], robots):
        d = fr[fr["robot"] == robot]
        order = [highlight] + sorted(x for x in d["method"] if x != highlight)
        d = d.set_index("method").loc[[o for o in order if o in set(d["method"])]].reset_index()
        y = np.arange(len(d))[::-1]
        colors = [ORANGE if m == highlight else (GREY if "Cartesian" in m or "Pilz" in m or "LC-IK" in m else BLUE)
                  for m in d["method"]]
        ax.barh(y, 100 * d["rate"], color=colors, height=0.68)
        ax.errorbar(100 * d["rate"], y, xerr=[100 * (d["rate"] - d["lo"]), 100 * (d["hi"] - d["rate"])], fmt="none",
                    ecolor="#3a3a3a", elinewidth=0.9, capsize=2)
        for yi, r in zip(y, d["rate"]):
            ax.text(1.5, yi, f"{100 * r:.0f}", va="center", ha="left", fontsize=6.8, color="white", fontweight="bold")
        ax.set_yticks(y)
        ax.set_yticklabels(d["method"], fontsize=7)
        ax.set_xlim(0, 100)
        ax.set_xlabel(xlabel)
        ax.set_title(ROBOT_NAMES.get(robot, robot), pad=6)
        ax.grid(axis="y", visible=False)
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(out, f"{name}.{ext}"), bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
# E3: gamma
# ---------------------------------------------------------------------------------------------------------------
def analyze_gamma(df, out):
    rows = []
    for (robot, gamma), g in df.groupby(["robot", "gamma"]):
        k, n = int(g["success"].sum()), len(g)
        lo, hi = wilson(k, n)
        m, q1, q3 = med_iqr(g.loc[g["success"] == 1, "time_s"])
        rows.append({"robot": robot, "gamma": gamma, "success": k / n, "ci_lo": lo, "ci_hi": hi, "n": n,
                     "time_median": m, "time_q1": q1, "time_q3": q3})
    t = pd.DataFrame(rows).sort_values(["robot", "gamma"])
    t.to_csv(os.path.join(out, "gamma_summary.csv"), index=False)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(DOUBLE, 2.5))
    for i, (robot, d) in enumerate(t.groupby("robot")):
        c = [BLUE, ORANGE][i % 2]
        name = ROBOT_NAMES.get(robot, robot)
        a1.semilogx(d["gamma"], 100 * d["success"], "o-", color=c, label=name, ms=4)
        a1.fill_between(d["gamma"], 100 * d["ci_lo"], 100 * d["ci_hi"], color=c, alpha=0.2, linewidth=0)
        a2.loglog(d["gamma"], 1000 * d["time_median"], "o-", color=c, label=name, ms=4)
        a2.fill_between(d["gamma"], 1000 * d["time_q1"], 1000 * d["time_q3"], color=c, alpha=0.2, linewidth=0)
    a1.set_xlabel(r"$\gamma$ (m/rad)")
    a1.set_ylabel("Success (%)")
    a1.set_ylim(0, 100)
    a2.set_xlabel(r"$\gamma$ (m/rad)")
    a2.set_ylabel("Planning time (ms)")
    a2.yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter("%g"))
    a2.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    a1.legend(loc="lower left")
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(out, f"fig_gamma.{ext}"), bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"[E3] {len(t)} (robot, gamma) cells")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", required=True, help="directory with the cca_exp_node CSVs")
    ap.add_argument("--out", default=None, help="output directory (default: <results>/analysis)")
    ap.add_argument("--min-success", type=float, default=0.5,
                    help="minimum success rate for a method to enter the common-success set (E1 and E2)")
    ap.add_argument("--figure-include-lc", action="store_true",
                    help="also plot the MoveIt + LC-IK ablation in the full-sequence figure (always in the table)")
    a = ap.parse_args()
    out = a.out or os.path.join(a.results, "analysis")
    os.makedirs(out, exist_ok=True)
    found = False
    for exp, fn in (("pose_goal", lambda d: analyze_pose_goal(d, out, a.min_success)),
                    ("full_sequence", lambda d: analyze_full_sequence(d, out, a.min_success, a.figure_include_lc)),
                    ("gamma", lambda d: analyze_gamma(d, out))):
        d = load(a.results, exp)
        if d is not None:
            found = True
            fn(d)
    if not found:
        raise SystemExit(f"No experiment CSVs found in {a.results}")
    print(f"Wrote summaries, tables and figures to {out}")


if __name__ == "__main__":
    main()
