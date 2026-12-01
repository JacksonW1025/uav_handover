#!/usr/bin/env python3
"""
Generate all 4 publication-grade 300 DPI figures and unified cf_final_metrics.json
in results/crazyflie-handover-v3-20261130/followup/.
"""

import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import TwoSlopeNorm

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_fuzz_validation import OUT_DIR, mann_whitney_u_and_a12

FOLLOWUP_DIR = OUT_DIR
DATA_DIR = os.path.join(FOLLOWUP_DIR, "data")
FIG_DIR = os.path.join(FOLLOWUP_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

with open(os.path.join(DATA_DIR, "f1_10seed_b120_matrix.json")) as f:
    f1 = json.load(f)
with open(os.path.join(DATA_DIR, "f2_40case_2to4_attribution.json")) as f:
    f2 = json.load(f)
with open(os.path.join(DATA_DIR, "f3_envelopes_transparency_overhead.json")) as f:
    f3 = json.load(f)

F1_ONLY = "--f1-only" in sys.argv

plt.rcParams.update({
    "font.sans-serif": ["DejaVu Sans", "Arial"],
    "mathtext.fontset": "dejavusans",
    "axes.edgecolor": "#334155",
    "axes.linewidth": 0.9,
    "axes.titlecolor": "#0F172A",
    "axes.labelcolor": "#1E293B",
    "xtick.color": "#334155",
    "ytick.color": "#334155",
    "savefig.dpi": 300,
})

METHOD_STYLE = {
    "Random-Uniform":   ("Random-Uniform",                           "#64748B", "--", 1.75),
    "Random-Walk":      ("Random-Walk",                              "#94A3B8", ":",  1.65),
    "Static-Entry":     ("Static-Entry",                             "#0284C7", "-",  1.95),
    "Tilt-Guided":      (r"Margin-Guided ($-\rho_{\mathrm{safe}}$)", "#D97706", "-",  2.10),
    "Lyapunov-SV":      (r"Lyapunov-SV ($S_V$)",                     "#0D9488", "-",  2.15),
    "Ours-NoDiversity": (r"HP-Flat ($\Sigma J_k$)",                  "#7C3AED", "-.", 2.05),
    "Ours-4Ch-Jk":      (r"HP-Static (4-Ch $J_k$)",                  "#DC2626", "-",  2.45),
}
METHODS = f1["methods"]

# =========================================================================
# FIG 1: fig_budget_curves.png (2x2: S1 & S2 x [Coverage Curve, Cumul Fails])
# =========================================================================
fig, axes = plt.subplots(2, 2, figsize=(13.8, 9.1), dpi=300)
fig.patch.set_facecolor("white")
steps = np.arange(1, f1["budget"] + 1)

for row_i, (st_key, st_title) in enumerate([
    ("S1_native_warmup", "Setting 1: Native Default Warmup (warmup = 1 reachable)"),
    ("S2_no_warmup",     "Setting 2: Warmup Disabled (warmup = 0, Safe-Zone Flat-Plateau)"),
]):
    rs_all = f1["settings"][st_key]
    by_m = {m: [r for r in rs_all if r["method"] == m] for m in METHODS}

    # Left col: Independent Root-Cause Coverage (/4) vs Budget
    ax = axes[row_i, 0]
    for m in METHODS:
        lbl, col, ls, lw = METHOD_STYLE[m]
        arr = np.array([r["cov_curve_indep"] for r in by_m[m]], dtype=float)
        mu = arr.mean(axis=0)
        sem = arr.std(axis=0) / np.sqrt(len(arr))
        zord = 5 if m in ("Ours-4Ch-Jk", "Ours-NoDiversity") else 3
        ax.plot(steps, mu, label=lbl, color=col, linestyle=ls, linewidth=lw, zorder=zord)
        ax.fill_between(steps, mu - sem, mu + sem, color=col, alpha=0.10, zorder=zord - 1)
    ax.set_xlim(1, 120)
    ax.set_ylim(0, 4.15)
    ax.set_xticks([10, 20, 40, 60, 80, 100, 120])
    ax.set_xlabel("Total Simulation Budget (incl. INVALID)", fontsize=9.2, fontweight="bold")
    ax.set_ylabel("Confirmed Independent Classes (/4)", fontsize=9.2, fontweight="bold")
    ax.set_title(
        f"{st_title}\nA{row_i+1}. Cumulative T1–T4 Independent Root-Cause Coverage (mean ± SEM)",
        fontsize=9.6, fontweight="bold", pad=8,
    )
    ax.grid(True, linestyle="--", color="#CBD5E1", alpha=0.55)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    # Right col: Cumulative Valid SAFETY_FAILUREs vs Budget
    ax = axes[row_i, 1]
    for m in METHODS:
        lbl, col, ls, lw = METHOD_STYLE[m]
        arr = np.array([r["fail_curve"] for r in by_m[m]], dtype=float)
        mu = arr.mean(axis=0)
        sem = arr.std(axis=0) / np.sqrt(len(arr))
        zord = 5 if m in ("Ours-4Ch-Jk", "Ours-NoDiversity") else 3
        ax.plot(steps, mu, label=lbl, color=col, linestyle=ls, linewidth=lw, zorder=zord)
        ax.fill_between(steps, mu - sem, mu + sem, color=col, alpha=0.10, zorder=zord - 1)
    ax.set_xlim(1, 120)
    ax.set_xticks([10, 20, 40, 60, 80, 100, 120])
    ax.set_xlabel("Total Simulation Budget (incl. INVALID)", fontsize=9.2, fontweight="bold")
    ax.set_ylabel("Cumulative Valid SAFETY_FAILUREs", fontsize=9.2, fontweight="bold")
    ax.set_title(
        f"{st_title}\nB{row_i+1}. Cumulative Valid Handover Failures (mean ± SEM, 10 seeds)",
        fontsize=9.6, fontweight="bold", pad=8,
    )
    ax.grid(True, linestyle="--", color="#CBD5E1", alpha=0.55)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    # Non-overlapping diagnostic callout in the clean upper-left open region
    arr_static = np.array([r["fail_curve"] for r in by_m["Ours-4Ch-Jk"]], dtype=float)
    end_y = float(arr_static.mean(axis=0)[-1])
    note_txt = (
        f"HP-Static (red): stalls at {end_y:.1f} fails\n"
        r"(pure $J_k$ lacks instability gradient)"
        if row_i == 0
        else f"HP-Static (red): stalls at {end_y:.1f} fails\n"
        r"(flat plateau without $-\rho_{\mathrm{safe}}$ / $S_V$)"
    )
    ax.text(
        0.03, 0.94, note_txt,
        transform=ax.transAxes,
        ha="left", va="top",
        fontsize=8.2,
        fontweight="bold",
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.38", facecolor="#FEF2F2", edgecolor="#FCA5A5", linewidth=0.95),
        zorder=8,
    )

handles, labels = axes[0, 0].get_legend_handles_labels()
fig.suptitle(
    r"F1 Pilot Ablation (10 Seeds × Budget 120): Pure Input-Side $J_k$ Limitations Motivating HandoverProbe",
    fontsize=11.4, fontweight="bold", color="#0F172A", y=0.985,
)
fig.legend(
    handles, labels,
    loc="upper center", bbox_to_anchor=(0.5, 0.946),
    ncol=4, fontsize=8.6, frameon=True, facecolor="#F8FAFC", edgecolor="#CBD5E1",
    columnspacing=1.5, handlelength=2.4,
)
plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.885], h_pad=2.1, w_pad=2.0)
fig1_path = os.path.join(FIG_DIR, "fig_budget_curves.png")
plt.savefig(fig1_path, dpi=300)
plt.close()

# =========================================================================
# FIG 2: fig_ttff_and_invalid.png (TTFF Boxplots + INVALID Gate Audit)
# =========================================================================
fig, axes = plt.subplots(1, 3, figsize=(16.8, 5.5), dpi=300)
fig.patch.set_facecolor("white")

short_lbls = [
    "Random\nUnif",
    "Random\nWalk",
    "Static\nEntry",
    "Margin\n" + r"($-\rho$)",
    "Lyapunov\n" + r"($S_V$)",
    "HP-Flat\n" + r"($\Sigma J_k$)",
    "HP-Static\n" + r"(4-Ch $J_k$)",
]
cols = [METHOD_STYLE[m][1] for m in METHODS]

# Panel A: Setting 1 4-Class Mean TTFF Boxplot
ax = axes[0]
rs_s1 = f1["settings"]["S1_native_warmup"]
by_s1 = {m: [r for r in rs_s1 if r["method"] == m] for m in METHODS}
data_s1_ttff = []
for m in METHODS:
    vals = []
    for r in by_s1[m]:
        t_list = [(r["ttff_indep"][f"T{k}"] if r["ttff_indep"][f"T{k}"] is not None else 121) for k in (1, 2, 3, 4)]
        vals.append(float(np.mean(t_list)))
    data_s1_ttff.append(vals)

bp = ax.boxplot(
    data_s1_ttff, patch_artist=True, widths=0.56, showmeans=True,
    medianprops=dict(color="#0F172A", linewidth=1.9),
    meanprops=dict(marker="D", markerfacecolor="#FFFFFF", markeredgecolor="#0F172A", markersize=4.2),
    whiskerprops=dict(color="#475569", linewidth=1.0),
    capprops=dict(color="#475569", linewidth=1.0),
    flierprops=dict(marker="o", markersize=4.5, markeredgecolor="#475569", alpha=0.8),
)
for patch, c in zip(bp["boxes"], cols):
    patch.set_facecolor(c)
    patch.set_alpha(0.76)
    patch.set_edgecolor("#1E293B")
    patch.set_linewidth(0.8)
ax.set_xticklabels(short_lbls, fontsize=8.0)
ax.set_ylabel("Mean 4-Class TTFF (Simulations, cap = 121)", fontsize=9.1, fontweight="bold")
ax.set_title("A. Setting 1 (Native Warmup): 4-Class Mean TTFF\n(Lower = Faster Coverage of T1–T4)", fontsize=9.7, fontweight="bold", pad=8)
ax.set_ylim(0, 115)
ax.grid(axis="y", linestyle="--", color="#CBD5E1", alpha=0.55)
ax.spines["top"].set_visible(False)
ax.spines["right"].set_visible(False)

# Panel B: Setting 2 (warmup=0) 4-Class Mean TTFF Boxplot
ax = axes[1]
rs_s2 = f1["settings"]["S2_no_warmup"]
by_s2 = {m: [r for r in rs_s2 if r["method"] == m] for m in METHODS}
data_s2_ttff = []
for m in METHODS:
    vals = []
    for r in by_s2[m]:
        t_list = [(r["ttff_indep"][f"T{k}"] if r["ttff_indep"][f"T{k}"] is not None else 121) for k in (1, 2, 3, 4)]
        vals.append(float(np.mean(t_list)))
    data_s2_ttff.append(vals)

bp2 = ax.boxplot(
    data_s2_ttff, patch_artist=True, widths=0.56, showmeans=True,
    medianprops=dict(color="#0F172A", linewidth=1.9),
    meanprops=dict(marker="D", markerfacecolor="#FFFFFF", markeredgecolor="#0F172A", markersize=4.2),
    whiskerprops=dict(color="#475569", linewidth=1.0),
    capprops=dict(color="#475569", linewidth=1.0),
    flierprops=dict(marker="o", markersize=4.5, markeredgecolor="#475569", alpha=0.8),
)
for patch, c in zip(bp2["boxes"], cols):
    patch.set_facecolor(c)
    patch.set_alpha(0.76)
    patch.set_edgecolor("#1E293B")
    patch.set_linewidth(0.8)
ax.set_xticklabels(short_lbls, fontsize=8.0)
ax.set_ylabel("Mean 4-Class TTFF (Simulations, cap = 121)", fontsize=9.1, fontweight="bold")
ax.set_title("B. Setting 2 (Warmup = 0): 4-Class Mean TTFF\n(Subtle T2 / T4-B Flat-Plateau Discovery Speed)", fontsize=9.7, fontweight="bold", pad=8)
ax.set_ylim(0, 125)
ax.grid(axis="y", linestyle="--", color="#CBD5E1", alpha=0.55)
ax.spines["top"].set_visible(False)
ax.spines["right"].set_visible(False)

# Panel C: Classic-Keep INVALID Interception Rate (%)
ax = axes[2]
x = np.arange(len(METHODS))
w = 0.36
inv_s1 = [100.0 * np.mean([r["invalid_filtered"] for r in by_s1[m]]) / 120.0 for m in METHODS]
inv_s2 = [100.0 * np.mean([r["invalid_filtered"] for r in by_s2[m]]) / 120.0 for m in METHODS]

# Subtle shaded highlight bands contrasting high-waste end-to-end baselines vs low-waste J_k arms
ax.axvspan(1.55, 4.45, color="#FEF2F2", alpha=0.72, zorder=0)
ax.axvspan(4.55, 6.45, color="#ECFDF5", alpha=0.72, zorder=0)

b1 = ax.bar(x - w/2, inv_s1, width=w, label="INVALID Filtered % (S1)", color="#DC2626", alpha=0.86, edgecolor="#1E293B", linewidth=0.6, zorder=3)
b2 = ax.bar(x + w/2, inv_s2, width=w, label="INVALID Filtered % (S2)", color="#F59E0B", alpha=0.88, edgecolor="#1E293B", linewidth=0.6, zorder=3)
for b in b1:
    ax.text(b.get_x() + b.get_width()/2, b.get_height() + 0.38, f"{b.get_height():.1f}", ha="center", va="bottom", fontsize=7.0, fontweight="bold", color="#7F1D1D")
for b in b2:
    ax.text(b.get_x() + b.get_width()/2, b.get_height() + 0.38, f"{b.get_height():.1f}", ha="center", va="bottom", fontsize=7.0, fontweight="bold", color="#92400E")

ax.text(3.0, 20.1, "End-to-End Baselines\n11.3%–16.5% INVALID", ha="center", va="center", fontsize=7.8, fontweight="bold", color="#991B1B")
ax.text(5.5, 11.4, "HP Ablations\n2.8%–6.4%\n(2×–5× lower)", ha="center", va="center", fontsize=7.8, fontweight="bold", color="#166534")

ax.set_xticks(x)
ax.set_xticklabels(short_lbls, fontsize=8.0)
ax.set_ylim(0, 23.5)
ax.set_ylabel("Classic-Keep INVALID Interception Rate (%)", fontsize=9.1, fontweight="bold")
ax.set_title(r"C. Classic-Keep Admissibility Gate ($\rho_{\mathrm{cls}} < 0.05$)" + "\n(Unflyable False Positives Blocked per Arm)", fontsize=9.7, fontweight="bold", pad=8)
ax.legend(fontsize=7.9, loc="upper right", frameon=True, facecolor="white", edgecolor="#CBD5E1", framealpha=0.95)
ax.grid(axis="y", linestyle="--", color="#CBD5E1", alpha=0.55, zorder=1)
ax.spines["top"].set_visible(False)
ax.spines["right"].set_visible(False)

fig.suptitle(
    r"F1 Pilot Ablation (10 Seeds × Budget 120): Discovery Speed (TTFF) & Classic-Keep INVALID Interception",
    fontsize=11.4, fontweight="bold", color="#0F172A", y=0.985,
)
plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.935], w_pad=1.9)
fig2_path = os.path.join(FIG_DIR, "fig_ttff_and_invalid.png")
plt.savefig(fig2_path, dpi=300)
plt.close()

if F1_ONLY:
    print("Regenerated F1 ablation figures only (frozen JSONs untouched):")
    for p in [fig1_path, fig2_path]:
        print(" ", p, f"({os.path.getsize(p)//1024} KB)")
    sys.exit(0)

# =========================================================================
# FIG 3: fig_attribution_benchmark.png (40-Case Exhaustive 2^4=16 Audit)
# =========================================================================
fig, axes = plt.subplots(1, 3, figsize=(16.5, 5.0), dpi=300)
fig.patch.set_facecolor("white")
cases = f2["cases"]
comp = [c for c in cases if c["n_sw"] >= 2]
sw_rep = [c for c in cases if c["repaired_pass"] is not None]

# Panel A: Exact Match Rate (All 40 vs Compound 20) & %HICS_k Repair
ax = axes[0]
b_names = ["Naive\nContract", "Single-Layer\nStrip", "Naive\nJ_k-argmax", "Module 2\n(Ours)"]
all_acc = [
    100*np.mean([c["exact_match_naive_log"] for c in cases]),
    100*np.mean([c["exact_match_single_strip"] for c in cases]),
    100*np.mean([c["exact_match_jk_argmax"] for c in cases]),
    100*np.mean([c["exact_match_m2"] for c in cases]),
]
comp_acc = [
    100*np.mean([c["exact_match_naive_log"] for c in comp]),
    100*np.mean([c["exact_match_single_strip"] for c in comp]),
    100*np.mean([c["exact_match_jk_argmax"] for c in comp]),
    100*np.mean([c["exact_match_m2"] for c in comp]),
]
xa = np.arange(len(b_names))
wa = 0.36
bars1 = ax.bar(xa - wa/2, all_acc, width=wa, label="All 40 Failures", color="#3B82F6", alpha=0.88, edgecolor="#1E293B", linewidth=0.6)
bars2 = ax.bar(xa + wa/2, comp_acc, width=wa, label="Compound ≥2 Layers (N=20)", color="#059669", alpha=0.88, edgecolor="#1E293B", linewidth=0.6)
for bs in (bars1, bars2):
    for b in bs:
        ax.text(b.get_x() + b.get_width()/2, b.get_height() + 1.5, f"{b.get_height():.0f}%", ha="center", va="bottom", fontsize=8, fontweight="bold")
ax.set_xticks(xa); ax.set_xticklabels(b_names, fontsize=8.5)
ax.set_ylim(0, 118)
ax.set_ylabel("Exact Minimal Root-Cause Match (%)", fontsize=9, fontweight="bold")
ax.set_title("A. Attribution Accuracy vs 2^4=16 Truth\n(Targeted Repair %HICS_k = 100.0%, 30/30)", fontsize=9.8, fontweight="bold", pad=8)
ax.legend(fontsize=8, loc="upper left", frameon=True, framealpha=0.92)
ax.grid(axis="y", linestyle="--", alpha=0.35)
ax.spines["top"].set_visible(False); ax.spines["right"].set_visible(False)

# Panel B: 3-Class Causal Label Precision / Recall / F1
ax = axes[1]
lm = f2["label_metrics"]
lbl_keys = ["INDEPENDENT_ROOT_CAUSE", "AMPLIFYING_CO_CAUSE", "NON_CAUSAL"]
lbl_short = ["Independent\nRoot Cause\n(TP=42)", "Amplifying\nCo-Cause\n(TP=11)", "Non-Causal\nViolation\n(TP=16)"]
prec = [100*lm[k]["precision"] for k in lbl_keys]
rec  = [100*lm[k]["recall"] for k in lbl_keys]
f1s  = [100*lm[k]["f1"] for k in lbl_keys]
xb = np.arange(3)
wb = 0.25
for offset, vals, name, col in [(-wb, prec, "Precision", "#0284C7"), (0, rec, "Recall", "#D97706"), (wb, f1s, "F1-Score", "#059669")]:
    bs = ax.bar(xb + offset, vals, width=wb, label=name, color=col, alpha=0.88, edgecolor="#1E293B", linewidth=0.6)
    for b in bs:
        ax.text(b.get_x() + b.get_width()/2, b.get_height() + 1.5, f"{b.get_height():.0f}%", ha="center", va="bottom", fontsize=7.5, fontweight="bold")
ax.set_xticks(xb); ax.set_xticklabels(lbl_short, fontsize=8.5)
ax.set_ylim(0, 118)
ax.set_ylabel("Score vs Exhaustive 2^4=16 Truth (%)", fontsize=9, fontweight="bold")
ax.set_title("B. Three-Class Causal Label Quality\n(|Δρ_safe| > 0.10 Co-Cause Criterion)", fontsize=9.8, fontweight="bold", pad=8)
ax.legend(fontsize=8, loc="lower left", frameon=True, framealpha=0.92)
ax.grid(axis="y", linestyle="--", alpha=0.35)
ax.spines["top"].set_visible(False); ax.spines["right"].set_visible(False)

# Panel C: Counterfactual Simulation Cost Compression vs Exhaustive 2^4 = 16
ax = axes[2]
strata_groups = [
    ("0 SW\n(Pure T1)", [c["m2_sims"] for c in cases if c["n_sw"] == 0]),
    ("1 SW\nLayer",    [c["m2_sims"] for c in cases if c["n_sw"] == 1]),
    ("2 SW\nLayers",   [c["m2_sims"] for c in cases if c["n_sw"] == 2]),
    ("3 SW\nLayers",   [c["m2_sims"] for c in cases if c["n_sw"] == 3]),
    ("Overall\n(N=40)",[c["m2_sims"] for c in cases]),
]
xc = np.arange(len(strata_groups))
means_c = [float(np.mean(v)) for _, v in strata_groups]
ax.bar(xc, means_c, width=0.52, color="#0D9488", alpha=0.9, edgecolor="#1E293B", linewidth=0.7, label="Module 2 Avg Sims")
ax.axhline(16.0, color="#DC2626", linestyle="--", linewidth=1.8, label="Exhaustive 2^4 = 16 Truth")
ax.axhline(7.0, color="#F59E0B", linestyle=":", linewidth=1.6, label="Software-Only 2^3 - 1 = 7")
for i, v in enumerate(means_c):
    ax.text(i, v + 0.4, f"{v:.2f}", ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#0F172A")
ax.set_xticks(xc); ax.set_xticklabels([n for n, _ in strata_groups], fontsize=8.5)
ax.set_ylim(0, 18.5)
ax.set_ylabel("Extra Counterfactual Simulations per Failure", fontsize=9, fontweight="bold")
ax.set_title("C. Counterfactual Attribution Cost\n(Avg 2.38 Sims -> 6.74× Cheaper than 2^4=16)", fontsize=9.8, fontweight="bold", pad=8)
ax.legend(fontsize=7.8, loc="center left", frameon=True, framealpha=0.92)
ax.grid(axis="y", linestyle="--", alpha=0.35)
ax.spines["top"].set_visible(False); ax.spines["right"].set_visible(False)

plt.tight_layout(w_pad=1.8)
fig3_path = os.path.join(FIG_DIR, "fig_attribution_benchmark.png")
plt.savefig(fig3_path, dpi=300)
plt.close()

# =========================================================================
# FIG 4: fig_2d_safe_envelopes.png (4 Dense 2D Safe Handover Envelopes)
# =========================================================================
fig, axes = plt.subplots(2, 2, figsize=(13.8, 10.0), dpi=300)
fig.patch.set_facecolor("white")
cmap = plt.cm.RdYlGn
norm = TwoSlopeNorm(vmin=-0.8, vcenter=0.0, vmax=0.8)

def make_grid(gdict, k_filter=None):
    xs = np.array(gdict["x_vals"])
    ys = np.array(gdict["y_vals"])
    Z = np.full((len(ys), len(xs)), np.nan)
    INV = np.zeros((len(ys), len(xs)), dtype=float)
    for pt in gdict["points"]:
        if k_filter is not None and pt["k"] != k_filter:
            continue
        Z[pt["j"], pt["i"]] = np.clip(pt["nn_rho"], -1.0, 1.0)
        INV[pt["j"], pt["i"]] = 1.0 if pt["invalid"] else 0.0
    return xs, ys, Z, INV

# Panel A: T1 Speed x Tailwind
ax = axes[0, 0]
xs, ys, Z, INV = make_grid(f3["envelopes"]["T1_speed_tailwind"])
im = ax.pcolormesh(xs, ys, Z, cmap=cmap, norm=norm, shading="auto")
ax.contour(xs, ys, Z, levels=[0.0], colors=["#0F172A"], linewidths=2.2)
ax.set_xlabel("Cruise Speed V (m/s)", fontsize=9, fontweight="bold")
ax.set_ylabel("Tailwind wx (m/s)", fontsize=9, fontweight="bold")
ax.set_title("A. T1 Physical Margin Envelope (PID→RL J-Turn, R=0.55m)\nSolid Black Line = Safe/Failure Redline (ρ_safe = 0)", fontsize=9.5, fontweight="bold", pad=6)
cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03); cb.set_label("ρ_safe (Neural)", fontsize=8)

# Panel B: T2 CoM x Speed (Heatmap = Orig-Poison -0.8; overlaid contours for Warm vs Cold vs Poison!)
ax = axes[0, 1]
xs, ys, Z_warm, INV2 = make_grid(f3["envelopes"]["T2_com_speed_modes"], k_filter=0)
_,  _,  Z_cold, _    = make_grid(f3["envelopes"]["T2_com_speed_modes"], k_filter=1)
_,  _,  Z_pois, _    = make_grid(f3["envelopes"]["T2_com_speed_modes"], k_filter=2)
im = ax.pcolormesh(xs, ys, Z_pois, cmap=cmap, norm=norm, shading="auto")
# Mark INVALID region (Classic < 0.05) with grey hatching
ax.contourf(xs, ys, INV2, levels=[0.5, 1.5], colors=["none"], hatches=["////"])
c1 = ax.contour(xs, ys, Z_pois, levels=[0.0], colors=["#7F1D1D"], linewidths=2.3, linestyles="-")
c2 = ax.contour(xs, ys, Z_cold, levels=[0.0], colors=["#1D4ED8"], linewidths=2.0, linestyles="--")
c3 = ax.contour(xs, ys, Z_warm, levels=[0.0], colors=["#065F46"], linewidths=2.0, linestyles=":")
# Legend proxy lines
from matplotlib.lines import Line2D
handles = [
    Line2D([0], [0], color="#7F1D1D", lw=2.3, ls="-",  label="Orig-Poison (-0.8): 73/337 fail (21.7%)"),
    Line2D([0], [0], color="#1D4ED8", lw=2.0, ls="--", label="Cold-Reset (l2f_reset): 25/337 fail (7.4%)"),
    Line2D([0], [0], color="#065F46", lw=2.0, ls=":",  label="Warm-Shadow (Mitigated): 13/337 fail (3.9%)"),
    Line2D([0], [0], color="#334155", lw=1.2, ls="-",  label="Hatched: Classic INVALID (ρ_cls < 0.05)"),
]
ax.legend(handles=handles, fontsize=7.3, loc="lower left", frameon=True, framealpha=0.92)
ax.set_xlabel("Battery CoM Shift (mm)", fontsize=9, fontweight="bold")
ax.set_ylabel("Cruise Speed V (m/s)", fontsize=9, fontweight="bold")
ax.set_title("B. T2 History Continuity Envelope (Right-Turn Brake)\nHeatmap = Orig-Poison (-0.8); Redlines Show 5.6× Shrinkage", fontsize=9.5, fontweight="bold", pad=6)
cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03); cb.set_label("ρ_safe (Orig-Poison)", fontsize=8)

# Panel C: T3 RefGap x Turn Radius
ax = axes[1, 0]
xs, ys, Z, INV = make_grid(f3["envelopes"]["T3_gap_radius"])
im = ax.pcolormesh(xs, ys, Z, cmap=cmap, norm=norm, shading="auto")
ax.contour(xs, ys, Z, levels=[0.0], colors=["#0F172A"], linewidths=2.2)
ax.set_xlabel("Reference Continuity Gap Δt_ref (ms)", fontsize=9, fontweight="bold")
ax.set_ylabel("Turn Radius R (m)", fontsize=9, fontweight="bold")
ax.set_title("C. T3 Reference Continuity Envelope (Banked Turn, V=1.55 m/s)\nSolid Black Line = Safe/Failure Redline (61/459 fail)", fontsize=9.5, fontweight="bold", pad=6)
cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03); cb.set_label("ρ_safe (Neural)", fontsize=8)

# Panel D: T4-B StaleHold x Turn-Exit Intensity
ax = axes[1, 1]
xs, ys, Z, INV = make_grid(f3["envelopes"]["T4_hold_entry"])
im = ax.pcolormesh(xs, ys, Z, cmap=cmap, norm=norm, shading="auto")
ax.contour(xs, ys, Z, levels=[0.0], colors=["#0F172A"], linewidths=2.2)
ax.set_xlabel("Downstream Stale Motor Hold Δt_deliv (ms)", fontsize=9, fontweight="bold")
ax.set_ylabel("Turn-Exit Speed V (m/s, R=0.58m)", fontsize=9, fontweight="bold")
ax.set_title("D. T4-B Actuation Delivery Envelope (Turn-Exit, Classic Valid 100%)\nSolid Black Line = Safe/Failure Redline (53/425 fail)", fontsize=9.5, fontweight="bold", pad=6)
cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03); cb.set_label("ρ_safe (Neural)", fontsize=8)

plt.tight_layout(h_pad=2.2, w_pad=2.0)
fig4_path = os.path.join(FIG_DIR, "fig_2d_safe_envelopes.png")
plt.savefig(fig4_path, dpi=300)
plt.close()

# =========================================================================
# Compile unified cf_final_metrics.json
# =========================================================================
summary_f1 = {}
for st in ["S1_native_warmup", "S2_no_warmup"]:
    rs = f1["settings"][st]
    by_m = {m: [r for r in rs if r["method"] == m] for m in METHODS}
    st_dict = {"methods": {}, "stats_ours_4ch_vs_others": {}}
    for m in METHODS:
        ml = by_m[m]
        st_dict["methods"][m] = {
            "avg_valid": float(np.mean([r["valid_evals"] for r in ml])),
            "avg_invalid": float(np.mean([r["invalid_filtered"] for r in ml])),
            "invalid_rate_pct": float(100.0 * np.mean([r["invalid_filtered"] for r in ml]) / 120.0),
            "avg_failures": float(np.mean([r["safety_failures"] for r in ml])),
            "avg_latent": float(np.mean([r["latent_count"] for r in ml])),
            "avg_indep_cov": float(np.mean([r["indep_classes_covered"] for r in ml])),
            "all4_rate_pct": float(100.0 * np.mean([1 if r["indep_classes_covered"] == 4 else 0 for r in ml])),
            "avg_causal_cov": float(np.mean([r["causal_classes_covered"] for r in ml])),
            "avg_aucc": float(np.mean([r["aucc"] for r in ml])),
            "class_hit_pct": {f"T{k}": float(100.0 * np.mean([1 if r["indep_counts"][f"T{k}"] > 0 else 0 for r in ml])) for k in (1,2,3,4)},
            "median_ttff": {
                f"T{k}": (int(np.median([r["ttff_indep"][f"T{k}"] for r in ml if r["ttff_indep"][f"T{k}"] is not None]))
                          if sum(1 for r in ml if r["ttff_indep"][f"T{k}"] is not None) >= 5 else None)
                for k in (1,2,3,4)
            },
        }
    x_cov = [r["indep_classes_covered"] for r in by_m["Ours-4Ch-Jk"]]
    x_aucc = [r["aucc"] for r in by_m["Ours-4Ch-Jk"]]
    for b in METHODS:
        if b == "Ours-4Ch-Jk": continue
        pc, a12c = mann_whitney_u_and_a12(x_cov, [r["indep_classes_covered"] for r in by_m[b]])
        pa, a12a = mann_whitney_u_and_a12(x_aucc, [r["aucc"] for r in by_m[b]])
        st_dict["stats_ours_4ch_vs_others"][b] = {
            "cov_p": pc, "cov_a12": a12c, "aucc_p": pa, "aucc_a12": a12a
        }
    summary_f1[st] = st_dict

final_metrics = {
    "branch_decision": "C",
    "branch_rationale": "Ours (J_k-Guided Fuzzing) does not consistently outperform Static-Entry, Tilt-Guided (-rho_safe), Lyapunov-SV, or Random-Uniform across Round 1 (Exp 1 & Exp 2) and Follow-up F1 (10-seed x 120-budget Setting 1 & Setting 2). By contrast, Module 2 (Reverse-Chain Counterfactual Peeling + Leave-One-In) achieves 100.0% (40/40) exact independent root-cause match vs exhaustive 2^4=16 ground truth and 100.0% (30/30) targeted software repair verification rate.",
    "oracle_spec": {
        "S1_crash": "z <= 0.05m or tilt > 80.0 deg or NaN",
        "S2_tilt_ceiling_deg": 47.0,
        "S3_rel_alt_loss_cm": 50.0,
        "classic_admissibility_eps": 0.05,
        "co_cause_delta_rho_threshold": 0.10,
    },
    "f1_10seed_b120": summary_f1,
    "t1_window_correlation_n250": f1["t1_window_corr"],
    "f2_40case_2to4_attribution": {
        "n_cases": len(cases),
        "n_compound_ge2": len(comp),
        "exact_match_all": {
            "module2": float(np.mean([c["exact_match_m2"] for c in cases])),
            "single_layer_strip": float(np.mean([c["exact_match_single_strip"] for c in cases])),
            "naive_jk_argmax": float(np.mean([c["exact_match_jk_argmax"] for c in cases])),
            "naive_contract_log": float(np.mean([c["exact_match_naive_log"] for c in cases])),
        },
        "exact_match_compound": {
            "module2": float(np.mean([c["exact_match_m2"] for c in comp])),
            "single_layer_strip": float(np.mean([c["exact_match_single_strip"] for c in comp])),
            "naive_jk_argmax": float(np.mean([c["exact_match_jk_argmax"] for c in comp])),
            "naive_contract_log": float(np.mean([c["exact_match_naive_log"] for c in comp])),
        },
        "three_class_label_metrics": f2["label_metrics"],
        "avg_counterfactual_sims": float(np.mean([c["m2_sims"] for c in cases])),
        "avg_3layer_sims": float(np.mean([c["m2_sims"] for c in cases if c["n_sw"] == 3])),
        "compression_vs_16": float(16.0 / np.mean([c["m2_sims"] for c in cases])),
        "targeted_repair_rate": float(np.mean([c["repaired_pass"] for c in sw_rep])),
        "targeted_repair_counts": [int(sum(c["repaired_pass"] for c in sw_rep)), len(sw_rep)],
        "multi_layer_masking_rate_compound": float(np.mean([c["m2_masking"] for c in comp])),
        "unconditional_sw_bug_count": int(sum(1 for c in cases if c["unconditional_sw"])),
    },
    "f3_2d_envelopes_summary": {
        "T1_speed_tailwind": {"n_pts": len(f3["envelopes"]["T1_speed_tailwind"]["points"]), "valid": sum(not p["invalid"] for p in f3["envelopes"]["T1_speed_tailwind"]["points"]), "fail": sum(p["failed"] for p in f3["envelopes"]["T1_speed_tailwind"]["points"])},
        "T2_com_speed_warm": {"valid": sum(not p["invalid"] for p in f3["envelopes"]["T2_com_speed_modes"]["points"] if p["k"]==0), "fail": sum(p["failed"] for p in f3["envelopes"]["T2_com_speed_modes"]["points"] if p["k"]==0)},
        "T2_com_speed_cold": {"valid": sum(not p["invalid"] for p in f3["envelopes"]["T2_com_speed_modes"]["points"] if p["k"]==1), "fail": sum(p["failed"] for p in f3["envelopes"]["T2_com_speed_modes"]["points"] if p["k"]==1)},
        "T2_com_speed_poison": {"valid": sum(not p["invalid"] for p in f3["envelopes"]["T2_com_speed_modes"]["points"] if p["k"]==2), "fail": sum(p["failed"] for p in f3["envelopes"]["T2_com_speed_modes"]["points"] if p["k"]==2)},
        "T3_gap_radius": {"valid": sum(not p["invalid"] for p in f3["envelopes"]["T3_gap_radius"]["points"]), "fail": sum(p["failed"] for p in f3["envelopes"]["T3_gap_radius"]["points"])},
        "T4B_hold_entry": {"valid": sum(not p["invalid"] for p in f3["envelopes"]["T4_hold_entry"]["points"]), "fail": sum(p["failed"] for p in f3["envelopes"]["T4_hold_entry"]["points"])},
    },
    "f3_transparency_20": {
        "all_pass": all(s["mitigated_pass"] for s in f3["transparency_20"]),
        "min_mitigated_rho": float(min(s["mitigated_rho"] for s in f3["transparency_20"])),
        "mean_delta_vs_t2": float(np.mean([s["delta_vs_t2"] for s in f3["transparency_20"]])),
        "mean_delta_vs_t3": float(np.mean([s["delta_vs_t3"] for s in f3["transparency_20"]])),
        "mean_delta_vs_t4": float(np.mean([s["delta_vs_t4"] for s in f3["transparency_20"]])),
    },
    "f3_runtime_overhead": f3["overhead"],
    "novel_failure_categories": [
        {"category": nv["category"], "count_in_pool": nv["count_in_pool"], "representative": nv["representative"]}
        for nv in f2["novel_failures"]
    ],
    "figures": [fig1_path, fig2_path, fig3_path, fig4_path],
}

metrics_path = os.path.join(FOLLOWUP_DIR, "cf_final_metrics.json")
with open(metrics_path, "w") as f:
    json.dump(final_metrics, f, indent=2)
print("Generated 4 300-DPI figures and saved:", metrics_path)
for p in [fig1_path, fig2_path, fig3_path, fig4_path]:
    print(" ", p, f"({os.path.getsize(p)//1024} KB)")
