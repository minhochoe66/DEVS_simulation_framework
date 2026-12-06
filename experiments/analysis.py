import os
import sys
import numpy as np
import pandas as pd
from scipy import stats
import statsmodels.api as sm
import statsmodels.formula.api as smf
from statsmodels.stats.anova import anova_lm
from statsmodels.stats.multitest import multipletests
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = os.path.join(ROOT, "results")
FIGURES = os.path.join(RESULTS, "figures")
GPP = ["A_star", "Theta_star", "RRT", "PRM", "ACO", "GA"]
LPP = ["DWA", "MPC", "SAC"]
LABEL = {"A_star": "A*", "Theta_star": "Theta*", "RRT": "RRT", "PRM": "PRM", "ACO": "ACO", "GA": "GA",
         "DWA": "DWA", "MPC": "MPC", "SAC": "SAC"}
MARKERS = dict(zip(GPP, ["o", "s", "^", "D", "v", "P"]))
GRAYS = dict(zip(LPP, ["0.15", "0.55", "0.85"]))
LINES = [dict(color="black", marker="o", ls="-"), dict(color="0.35", marker="s", ls="--"),
         dict(color="0.6", marker="^", ls=":")]
WEIGHT = 0.6

plt.rcParams.update({"font.family": "Times New Roman", "font.size": 8, "axes.linewidth": 0.6,
                     "xtick.major.width": 0.6, "ytick.major.width": 0.6, "xtick.direction": "in",
                     "ytick.direction": "in", "legend.frameon": False, "mathtext.fontset": "stix"})


def name(gpp, lpp):
    return f"{LABEL[gpp]}+{LABEL[lpp]}"


def ci(x):
    x = np.asarray(x, float)
    x = x[~np.isnan(x)]
    if len(x) < 2:
        return np.nan
    return stats.t.ppf(0.975, len(x) - 1) * x.std(ddof=1) / np.sqrt(len(x))


def wilson(k, n):
    if n == 0:
        return np.nan, np.nan
    p, z = k / n, 1.959964
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return centre - half, centre + half


def summary(df, keys):
    rows = []
    for key, g in df.groupby(keys, sort=False):
        ok = g[g.success]
        lo, hi = wilson(int(g.success.sum()), len(g))
        rows.append(dict(zip(keys, key if isinstance(key, tuple) else (key,)),
                         runs=len(g), success=g.success.mean(), success_lo=lo, success_hi=hi,
                         collision=(g.outcome == "collision").mean(), timeout=(g.outcome == "timeout").mean(),
                         travel_time=ok.travel_time.mean(), travel_time_ci=ci(ok.travel_time),
                         path_length=ok.path_length.mean(), path_length_ci=ci(ok.path_length),
                         planned_length=g.planned_length.mean(), replans=g.replans.mean(), replans_ci=ci(g.replans),
                         gpp_ms=1000 * g.gpp_time.sum() / g.gpp_calls.sum(),
                         lpp_ms=1000 * g.lpp_time.sum() / g.lpp_calls.sum(),
                         lpp_ms_ci=ci(1000 * g.lpp_time / g.lpp_calls),
                         planning_time=(g.gpp_time + g.lpp_time).mean(),
                         planning_time_ci=ci(g.gpp_time + g.lpp_time)))
    return pd.DataFrame(rows)


def scale(x, higher_is_better):
    span = x.max() - x.min()
    if span == 0:
        return pd.Series(1.0, index=x.index)
    return (x - x.min()) / span if higher_is_better else (x.max() - x) / span


def indices(table, weight=WEIGHT):
    t = table.copy()
    t["Sp"] = (scale(t.path_length, False) + scale(t.travel_time, False) + scale(t.success, True)
               + scale(t.replans, False)) / 4
    efficiency = np.log10((t.success / t.planning_time).where(t.success > 0))
    t["Se"] = scale(efficiency, True).fillna(0.0)
    t["S_bal"] = weight * t.Sp + (1 - weight) * t.Se
    return t.sort_values("S_bal", ascending=False).reset_index(drop=True)


def sensitivity(table, weights=np.linspace(0, 1, 101)):
    base = indices(table)
    order = list(zip(base.gpp, base.lpp))
    rows = []
    for w in weights:
        t = indices(table, w)
        rank = {(g, l): k + 1 for k, (g, l) in enumerate(zip(t.gpp, t.lpp))}
        tau = stats.kendalltau([rank[c] for c in order], range(1, len(order) + 1)).statistic
        rows.append(dict(weight=w, tau=tau, top=name(t.gpp[0], t.lpp[0]), second=name(t.gpp[1], t.lpp[1]),
                         **{name(g, l): rank[(g, l)] for g, l in order}))
    return pd.DataFrame(rows)


def anova(df):
    ok = df[df.success].copy()
    ok["log_planning"] = np.log10(ok.gpp_time + ok.lpp_time)
    out = []
    for metric in ("travel_time", "path_length", "replans", "log_planning"):
        model = smf.ols(f"{metric} ~ C(gpp) * C(lpp) + C(obstacles)", data=ok).fit()
        table = anova_lm(model, typ=2)
        for factor, row in table.iterrows():
            if factor != "Residual":
                out.append(dict(metric=metric, factor=factor, df=row.df, statistic=row.F, p=row["PR(>F)"],
                                partial_eta2=row.sum_sq / (row.sum_sq + table.sum_sq["Residual"])))
    data = df.assign(success=df.success.astype(int))
    full = smf.glm("success ~ C(gpp) + C(lpp) + C(obstacles)", data=data, family=sm.families.Binomial()).fit()
    for factor in ("gpp", "lpp", "obstacles"):
        reduced = smf.glm("success ~ " + " + ".join(f"C({f})" for f in ("gpp", "lpp", "obstacles") if f != factor),
                          data=data, family=sm.families.Binomial()).fit()
        lr = 2 * (full.llf - reduced.llf)
        dof = full.df_model - reduced.df_model
        out.append(dict(metric="success", factor=f"C({factor})", df=dof, statistic=lr, p=stats.chi2.sf(lr, dof),
                        partial_eta2=np.nan))
    return pd.DataFrame(out)


def paired(df, metric, a, b):
    rows = []
    for fleet, g in df.groupby("fleet"):
        x = g[(g.gpp == a[0]) & (g.lpp == a[1])].set_index("replication")[metric]
        y = g[(g.gpp == b[0]) & (g.lpp == b[1])].set_index("replication")[metric]
        d = (x - y).dropna()
        if len(d) < 2:
            continue
        varies = not np.allclose(d, d.mean())
        t = stats.ttest_rel(x[d.index], y[d.index]) if varies else None
        w = stats.wilcoxon(d) if varies else None
        base, half = y[d.index].mean(), ci(d) if varies else 0.0
        rows.append(dict(fleet=fleet, metric=metric, a=name(*a), b=name(*b), mean_a=x.mean(), mean_b=y.mean(),
                         diff=d.mean(), diff_ci=half, rel=100 * d.mean() / base, rel_ci=100 * half / base,
                         t_p=t.pvalue if t else np.nan, wilcoxon_p=w.pvalue if w else np.nan, n=len(d)))
    out = pd.DataFrame(rows)
    tested = out.t_p.notna() if len(out) else []
    if len(out):
        out.loc[tested, "t_p_holm"] = multipletests(out.t_p[tested], method="holm")[1]
        out.loc[tested, "wilcoxon_p_holm"] = multipletests(out.wilcoxon_p[tested], method="holm")[1]
    return out


def save(fig, filename):
    os.makedirs(FIGURES, exist_ok=True)
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(FIGURES, f"{filename}.{ext}"), dpi=600, bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)


def tag(ax, letter):
    ax.set_title(f"({letter})", fontsize=8, loc="left")


def figure_baseline(gpp, lpp, period):
    fig, axes = plt.subplots(2, 2, figsize=(6.5, 4.3))
    levels = sorted(gpp.occupancy.unique())
    for k, g in enumerate(GPP):
        s = gpp[gpp.gpp == g].set_index("occupancy").reindex(levels)
        x = np.arange(len(levels)) + (k - 2.5) * 0.05
        style = dict(color="black", lw=0.6, marker=MARKERS[g], ms=3.5, mfc="white", mew=0.7, label=LABEL[g])
        axes[0, 0].plot(x, s.gpp_ms, **style)
        axes[0, 1].errorbar(x, s.path_length, yerr=s.path_length_ci, capsize=1.5, elinewidth=0.5, **style)
    axes[0, 0].set_yscale("log")
    axes[0, 0].set_ylim(top=40 * gpp.gpp_ms.max())
    for ax in axes[0]:
        ax.set_xticks(range(len(levels)), [f"{100 * v:.0f}%" for v in levels])
        ax.set_xlabel("Static occupancy")
    axes[0, 0].set_ylabel("GPP time per call (ms)")
    axes[0, 1].set_ylabel("Travelled path length (m)")
    axes[0, 0].legend(ncol=3, fontsize=7, handlelength=1.5, columnspacing=0.8, loc="upper center")
    counts = sorted(lpp.obstacles.unique())
    for k, l in enumerate(LPP):
        s = lpp[lpp.lpp == l].set_index("obstacles").reindex(counts)
        x = np.arange(len(counts)) + (k - 1) * 0.07
        style = dict(color=LINES[k]["color"], ls=LINES[k]["ls"], marker=LINES[k]["marker"], lw=0.8, ms=3.5,
                     mfc="white", mew=0.8, label=l)
        axes[1, 0].errorbar(x, s.travel_time, yerr=s.travel_time_ci, capsize=1.5, elinewidth=0.5, **style)
        axes[1, 1].errorbar(x, s.lpp_ms, yerr=s.lpp_ms_ci, capsize=1.5, elinewidth=0.5, **style)
    axes[1, 1].axhline(1000 * period, color="0.5", lw=0.6, ls=(0, (4, 2)))
    axes[1, 1].text(len(counts) - 1.1, 1000 * period * 0.8, f"Control period {1000 * period:.0f} ms", ha="right",
                    va="top", fontsize=7, color="0.3")
    axes[1, 1].set_yscale("log")
    for ax in axes[1]:
        ax.set_xticks(range(len(counts)), counts)
        ax.set_xlabel("Number of moving obstacles")
    axes[1, 0].set_ylabel("Travel time (s)")
    axes[1, 1].set_ylabel("LPP time per call (ms)")
    axes[1, 0].legend(fontsize=7, loc="upper left")
    for ax, letter in zip(axes.ravel(), "abcd"):
        tag(ax, letter)
    fig.tight_layout(w_pad=1.5, h_pad=1.2)
    save(fig, "Fig10_baseline")


def figure_combination(e2, ranked, sens):
    fig = plt.figure(figsize=(6.5, 4.6))
    grid = fig.add_gridspec(2, 2, height_ratios=[1, 1.1], hspace=0.45, wspace=0.3)
    pooled = summary(e2, ["gpp", "lpp"]).set_index(["gpp", "lpp"])
    ax = fig.add_subplot(grid[0, 0])
    for k, l in enumerate(LPP):
        s = pooled.xs(l, level="lpp").reindex(GPP)
        x = np.arange(len(GPP)) + (k - 1) * 0.27
        ax.bar(x, 100 * s.success, width=0.27, color=GRAYS[l], ec="black", lw=0.4, label=l)
        ax.errorbar(x, 100 * s.success, yerr=100 * np.clip([s.success - s.success_lo, s.success_hi - s.success], 0, None),
                    fmt="none", ecolor="black", elinewidth=0.5, capsize=1.2)
    ax.set_xticks(range(len(GPP)), [LABEL[g] for g in GPP])
    ax.set_ylabel("Success rate (%)")
    ax.set_ylim(0, 109)
    ax.legend(ncol=3, fontsize=7, loc="lower right", bbox_to_anchor=(1.0, 1.01), borderaxespad=0, handlelength=1.2)
    tag(ax, "a")
    ax = fig.add_subplot(grid[0, 1])
    for k, l in enumerate(LPP):
        data = [e2[(e2.gpp == g) & (e2.lpp == l) & e2.success].travel_time for g in GPP]
        parts = ax.boxplot(data, positions=np.arange(len(GPP)) + (k - 1) * 0.27, widths=0.22, patch_artist=True,
                           showfliers=False, medianprops=dict(color="black", lw=0.8), whiskerprops=dict(lw=0.5),
                           capprops=dict(lw=0.5), boxprops=dict(lw=0.5))
        for b in parts["boxes"]:
            b.set_facecolor(GRAYS[l])
    ax.set_xticks(range(len(GPP)), [LABEL[g] for g in GPP])
    ax.set_ylabel("Travel time of successful runs (s)")
    tag(ax, "b")
    ax = fig.add_subplot(grid[1, 0])
    names = [name(g, l) for g, l in zip(ranked.gpp, ranked.lpp)]
    y = np.arange(len(ranked))[::-1]
    ax.barh(y, WEIGHT * ranked.Sp, color="0.3", ec="black", lw=0.4, height=0.7, label=r"$w\,S_p$")
    ax.barh(y, (1 - WEIGHT) * ranked.Se, left=WEIGHT * ranked.Sp, color="0.85", ec="black", lw=0.4, height=0.7,
            label=r"$(1-w)\,S_e$")
    ax.set_yticks(y, names, fontsize=6.5)
    ax.set_xlabel(r"Balanced score $S_{bal}$ ($w$ = 0.6)")
    ax.set_xlim(0, 1)
    ax.legend(fontsize=7, loc="lower right")
    tag(ax, "c")
    ax = fig.add_subplot(grid[1, 1])
    for k, label in enumerate(names[:3]):
        ax.plot(sens.weight, sens[label], lw=1.0, label=label, **{**LINES[k], "marker": None})
    ax.axvline(WEIGHT, color="0.5", lw=0.5, ls=":")
    ax.set_xlabel(r"Weight $w$ of $S_p$")
    ax.set_ylabel("Rank")
    worst = int(sens[names[:3]].max().max())
    ax.set_yticks(range(1, worst + 1))
    ax.set_ylim(worst + 0.5, 0.5)
    ax.legend(fontsize=6.5, loc="best")
    tag(ax, "d")
    save(fig, "Fig11_combination")


def operation_summary(e3, contact):
    rows = []
    for (g, l, fleet), runs in e3.groupby(["gpp", "lpp", "fleet"], sort=False):
        done = runs[runs.incomplete_jobs == 0]
        lo, hi = wilson(len(done), len(runs))
        row = dict(gpp=g, lpp=l, fleet=fleet, runs=len(runs), completed=len(done) / len(runs), completed_lo=lo,
                   completed_hi=hi, contact=(runs.min_separation < contact).mean(), min_separation=runs.min_separation.min())
        for metric in ("lead_time", "travel_distance", "makespan"):
            row[metric], row[metric + "_ci"] = done[metric].mean(), ci(done[metric])
        rows.append(row)
    return pd.DataFrame(rows)


def figure_operation(summary_table, combos):
    fig, axes = plt.subplots(2, 2, figsize=(6.5, 4.3))
    panels = (("lead_time", "Mean lead time (s)"), ("travel_distance", "Travel distance per AMR (m)"),
              ("makespan", "Makespan (s)"), ("completed", "Runs completing all jobs (%)"))
    for k, (g, l) in enumerate(combos):
        s = summary_table[(summary_table.gpp == g) & (summary_table.lpp == l)].sort_values("fleet")
        x = s.fleet + (k - (len(combos) - 1) / 2) * 0.12
        style = dict(lw=0.8, ms=3.2, mfc="white", mew=0.8, capsize=1.5, elinewidth=0.5, label=name(g, l), **LINES[k])
        for ax, (metric, label) in zip(axes.ravel(), panels):
            if metric == "completed":
                err = 100 * np.clip([s.completed - s.completed_lo, s.completed_hi - s.completed], 0, None)
                ax.errorbar(x, 100 * s.completed, yerr=err, **style)
            else:
                ax.errorbar(x, s[metric], yerr=s[metric + "_ci"], **style)
            ax.set_ylabel(label)
    for ax in (axes[0, 0], axes[1, 0]):
        ax.set_yscale("log")
        low, high = ax.get_ylim()
        ticks = [t for t in (200, 300, 500, 1000, 2000, 3000, 5000, 10000, 20000) if low <= t <= high]
        ax.set_yticks(ticks, [f"{t:,}" for t in ticks])
        ax.minorticks_off()
    axes[0, 1].yaxis.set_major_formatter(plt.FuncFormatter(lambda v, _: f"{v:,.0f}"))
    axes[1, 1].set_ylim(50, 102)
    axes[0, 0].legend(fontsize=7)
    for ax, letter in zip(axes.ravel(), "abcd"):
        ax.set_xlabel("Number of AMRs")
        ax.set_xticks(sorted(summary_table.fleet.unique()))
        tag(ax, letter)
    fig.tight_layout(w_pad=1.5, h_pad=1.2)
    save(fig, "Fig12_operation")


def figure_environments():
    sys.path.insert(0, ROOT)
    from experiments.algorithm_level import load_configuration
    from Environment.NavigationScenario import scenario, free_space, shortest_route
    from matplotlib.patches import Circle, Rectangle
    configuration = load_configuration()
    g = configuration.getConfiguration
    clearance = g("robot_radius") + g("safety_margin")
    panels = [("(a) 5% occupancy", g("occupancyLevels")[0], 0, False, None),
              ("(b) 15% occupancy", g("occupancyLevels")[1], 0, False, None),
              ("(c) 25% occupancy", g("occupancyLevels")[2], 0, False, None),
              ("(d) E1, 7 moving obstacles", 0.0, g("sparseObstacles")[-1], False, g("sensing_range")),
              ("(e) E2, 30 moving obstacles", g("combinationOccupancy"), g("denseObstacles")[-1], True, None)]
    fig, axes = plt.subplots(1, 5, figsize=(6.5, 1.62))
    for ax, (title, level, n, block, band) in zip(axes, panels):
        world = scenario(configuration, 1, level, n, block, band)
        for r in world["rects"][:-4]:
            ax.add_patch(Rectangle(r[:2], r[2] - r[0], r[3] - r[1], fc="0.55", ec="none"))
        for r in world["blocks"]:
            ax.add_patch(Rectangle(r[:2], r[2] - r[0], r[3] - r[1], fc="white", ec="black", lw=0.6, hatch="////"))
        if block:
            route = np.array(shortest_route(free_space(world["rects"], g("mapSize"), clearance), world["start"],
                                            world["goal"]))
            ax.plot(route[:, 0], route[:, 1], color="black", lw=0.6, ls=(0, (2, 1.5)))
        for x, y in world["obstacles"]:
            ax.add_patch(Circle((x, y), g("obstacle_radius"), fc="white", ec="black", lw=0.5))
        ax.plot(*world["start"], marker="^", color="black", ms=4)
        ax.plot(*world["goal"], marker="*", color="black", ms=6)
        ax.set_xlim(0, g("mapSize"))
        ax.set_ylim(0, g("mapSize"))
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(title, fontsize=7, pad=2)
    fig.tight_layout(w_pad=0.4)
    save(fig, "Fig8_environments")


def main():
    sys.path.insert(0, ROOT)
    from experiments.algorithm_level import load_configuration
    figure_environments()
    algorithm = pd.read_csv(os.path.join(RESULTS, "algorithm_level.csv"))
    algorithm["success"] = algorithm.success.astype(str) == "True"
    gpp = summary(algorithm[algorithm.experiment == "E1-GPP"], ["gpp", "occupancy"])
    lpp = summary(algorithm[algorithm.experiment == "E1-LPP"], ["lpp", "obstacles"])
    e2 = algorithm[algorithm.experiment == "E2"]
    ranked = indices(summary(e2, ["gpp", "lpp"]))
    sens = sensitivity(summary(e2, ["gpp", "lpp"]))
    tables = {"E1_gpp": gpp, "E1_lpp": lpp, "E2_combinations": ranked, "E2_by_density": summary(e2, ["lpp", "obstacles"]),
              "E2_sensitivity": sens, "E2_anova": anova(e2)}
    for filename, table in tables.items():
        table.to_csv(os.path.join(RESULTS, f"{filename}.csv"), index=False)
    figure_baseline(gpp, lpp, load_configuration().getConfiguration("dt"))
    figure_combination(e2, ranked, sens)
    path = os.path.join(RESULTS, "operation_level.csv")
    if os.path.exists(path):
        e3 = pd.read_csv(path)
        combos = list(dict.fromkeys(zip(e3.gpp, e3.lpp)))
        complete = e3[e3.incomplete_jobs == 0]
        tests = pd.concat([paired(complete, m, a, b) for m in ("lead_time", "travel_distance", "makespan")
                           for i, a in enumerate(combos) for b in combos[i + 1:]])
        tests.to_csv(os.path.join(RESULTS, "E3_paired.csv"), index=False)
        table = operation_summary(e3, 2 * load_configuration().getConfiguration("robot_radius"))
        table.to_csv(os.path.join(RESULTS, "E3_summary.csv"), index=False)
        figure_operation(table, combos)


if __name__ == "__main__":
    main()
