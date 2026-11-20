#!/usr/bin/env python3
"""Data figures of the report: RPE over time, summary bars, error vs. motion, RANSAC iterations.

Usage: make_figures.py <logs dir> <frame.npz> <figures dir>
Full-width figures are drawn 14 in wide and column figures 7 in wide, both with 16 pt text,
so that the text is about 8 pt in the report.
"""
import os
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pubstyle import PALETTE, FigureStyle, apply_publication_style, finalize_figure, make_trend, make_grouped_bar

G, FRAME, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
apply_publication_style(FigureStyle(font_size=16, axes_linewidth=2.0))

M = ["5pt", "8pt", "2pt", "arun"]
NAME = {"5pt": "5-point (Nistér)", "8pt": "8-point (Longuet-Higgins)", "2pt": "2-point (known R)",
        "arun": "Arun 3-point (3D-3D)"}
COL = {"5pt": PALETTE["blue_main"], "8pt": PALETTE["red_strong"], "2pt": PALETTE["teal"],
       "arun": PALETTE["violet"]}
GT = PALETTE["gray_dark"]
WIN = 11  # running median over about 1 s


def load(name):
    d = np.genfromtxt(os.path.join(G, name + ".csv"), delimiter=",", names=True)
    return d


R = {m: load(m + "_ransac") for m in M}
N = {m: load(m + "_noransac") for m in M}
S = {m: load("minimal_sample/%s_ransac" % m) for m in M}
t0 = min(d["stamp"][0] for d in R.values())


def run_med(y):
    h = WIN // 2
    return np.array([np.nanmedian(y[max(0, i - h):i + h + 1]) for i in range(len(y))])


def series(ax, d, col, color, label, scale=1.0):
    t = d["stamp"] - t0
    y = d[col] * scale
    ax.plot(t, y, color=color, lw=0.7, alpha=0.22)
    ax.plot(t, run_med(y), color=color, lw=2.4, label=label)


def ref(ax, y, text):
    ax.axhline(y, color="black", ls=(0, (5, 4)), lw=1.3)
    ax.text(1.005, y, text, transform=ax.get_yaxis_transform(), va="center", fontsize=13)


def gt_panel(ax, d):
    t, y = d["stamp"] - t0, 100 * d["gt_step_m"]
    ax.plot(t, y, color=GT, lw=0.6, alpha=0.3)
    ax.plot(t, run_med(y), color=GT, lw=2.0)
    ax.set_ylabel("GT motion\n[cm/frame]")
    ax.set_xlabel("time [s]")
    ax.set_ylim(0, 12)


def deg2chord(a):
    return 2 * np.sqrt(2) * np.sin(np.radians(a) / 2)


def chord2deg(c):
    return np.degrees(2 * np.arcsin(np.clip(c / (2 * np.sqrt(2)), -1, 1)))


def clipped(y, lim):
    return 100.0 * np.mean(y > lim)


# ---------------------------------------------------------------- D1: RANSAC iterations
fig, ax = plt.subplots(figsize=(7, 4.6))
eps = np.linspace(0, 0.7, 300)
for s, c in ((2, PALETTE["green_3"]), (5, PALETTE["blue_main"]), (8, PALETTE["red_strong"])):
    w = (1 - eps) ** s
    ax.plot(eps, 1 / w, color=c, lw=2.5)
    with np.errstate(divide="ignore"):
        ax.plot(eps[1:], np.log(0.01) / np.log(1 - w[1:]), color=c, lw=2.0, ls=(0, (5, 3)))
inl = np.median(R["5pt"]["inliers"] / R["5pt"]["matches"])
ax.axvline(1 - inl, color=GT, lw=1.3, ls=":")
ax.text(1 - inl + 0.012, 1.25, "office sequence,\n5-point: ε = %.2f" % (1 - inl), fontsize=13, va="bottom")
ax.set_yscale("log")
ax.set_xlim(0, 0.7)
ax.set_ylim(1, 2e4)
ax.set_xlabel("outlier ratio ε")
ax.set_ylabel("RANSAC iterations")
handles = [Line2D([], [], color=c, lw=2.5, label="s = %d" % s) for s, c in
           ((2, PALETTE["green_3"]), (5, PALETTE["blue_main"]), (8, PALETTE["red_strong"]))]
handles += [Line2D([], [], color="black", lw=2.0, label="expected"),
            Line2D([], [], color="black", lw=2.0, ls=(0, (5, 3)), label="99 % confidence")]
fig.legend(handles=handles, ncol=3, fontsize=13, loc="upper center", bbox_to_anchor=(0.55, 1.0),
           handlelength=2.0, columnspacing=1.2)
finalize_figure(fig, os.path.join(OUT, "fig_ransac_iters"), pad=1.0, rect=(0, 0, 1, 0.84))

# ---------------------------------------------------------------- dataset frame
fr = np.load(FRAME)
fig, axs = plt.subplots(1, 2, figsize=(14, 4.9), gridspec_kw={"wspace": 0.04, "width_ratios": [1, 1.12]})
axs[0].imshow(fr["rgb"])
axs[0].set_title("(a) RGB image, 720 × 480 px", fontsize=16)
im = axs[1].imshow(np.clip(fr["depth"], 0, 15), cmap="viridis")
axs[1].set_title("(b) depth image (z coordinate)", fontsize=16)
for a in axs:
    a.set_xticks([])
    a.set_yticks([])
    for sp in a.spines.values():
        sp.set_visible(False)
cb = fig.colorbar(im, ax=axs[1], fraction=0.046, pad=0.02)
cb.set_label("depth [m] (clipped at 15 m)")
cb.outline.set_visible(False)
finalize_figure(fig, os.path.join(OUT, "fig_dataset"), pad=0.6, tight_bbox=True)

# ---------------------------------------------------------------- D4: rotation error over time
fig, (ax, ax2) = plt.subplots(2, 1, figsize=(14, 6.4), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
for m in ("5pt", "8pt"):
    series(ax, R[m], "rot_deg", COL[m], NAME[m])
ax.plot(R["2pt"]["stamp"] - t0, R["2pt"]["rot_deg"], color=COL["2pt"], lw=2.4, clip_on=False, zorder=4,
        label=NAME["2pt"] + ": 0 (GT rotation)")
ref(ax, 1.0, "1°")
ax.set_ylim(0, 2.0)
ax.set_ylabel("rotation RPE [°]")
sec = ax.secondary_yaxis("right", functions=(deg2chord, chord2deg))
sec.set_ylabel(r"chordal distance $\|R-\hat R\|_F$", labelpad=30)
ax.legend(ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.17), fontsize=15)
gt_panel(ax2, R["5pt"])
finalize_figure(fig, os.path.join(OUT, "fig_rot_2d"), pad=1.0)
print("rotation > 2 deg: 5pt %.1f %%, 8pt %.1f %%" % (clipped(R["5pt"]["rot_deg"], 2), clipped(R["8pt"]["rot_deg"], 2)))

# ---------------------------------------------------------------- D4: translation error over time
fig, (ax, ax2) = plt.subplots(2, 1, figsize=(14, 6.4), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
for m in ("5pt", "8pt", "2pt"):
    series(ax, R[m], "tran_unit", COL[m], NAME[m])
ref(ax, 0.5, "0.5")
ref(ax, 0.1, "0.1")
ax.set_ylim(0, 2.0)
ax.set_ylabel("translation RPE\n(unit vectors)")
ax.legend(ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.17), fontsize=15)
gt_panel(ax2, R["5pt"])
finalize_figure(fig, os.path.join(OUT, "fig_tran_2d"), pad=1.0)

# ---------------------------------------------------------------- D5: Arun over time
d = R["arun"]
fig, axs = plt.subplots(3, 1, figsize=(14, 8.2), sharex=True, gridspec_kw={"height_ratios": [2.2, 2.2, 2.2]})
series(axs[0], d, "rot_deg", COL["arun"], NAME["arun"])
ref(axs[0], 0.1, "0.1°")
axs[0].set_yscale("log")
axs[0].set_ylim(3e-3, 3)
axs[0].set_ylabel("rotation RPE [°]")
sec = axs[0].secondary_yaxis("right", functions=(deg2chord, chord2deg))
sec.set_ylabel(r"$\|R-\hat R\|_F$", labelpad=40)
series(axs[1], d, "tran_unit", COL["arun"], NAME["arun"])
ref(axs[1], 0.1, "0.1")
axs[1].set_ylim(0, 0.5)
axs[1].set_ylabel("translation RPE\n(unit vectors)")
series(axs[2], d, "tran_m", COL["arun"], "translation RPE", scale=100)
axs[2].plot(d["stamp"] - t0, run_med(100 * d["gt_step_m"]), color=GT, lw=2.0, label="GT motion between frames (1 s median)")
axs[2].set_ylim(0, 12)
axs[2].set_ylabel("[cm]")
axs[2].set_xlabel("time [s]")
axs[2].legend(ncol=2, loc="upper right", fontsize=14, bbox_to_anchor=(1.0, 1.12))
finalize_figure(fig, os.path.join(OUT, "fig_arun"), pad=1.0)
print("arun rotation > 3 deg: %.1f %%, unit translation > 0.5: %.1f %%, cm > 12: %.1f %%" % (
    clipped(d["rot_deg"], 3), clipped(d["tran_unit"], 0.5), clipped(100 * d["tran_m"], 12)))

# ---------------------------------------------------------------- summary: medians per variant
cats = [NAME[m].split(" (")[0] if m != "arun" else "Arun (3D-3D)" for m in M]
variants = [("RANSAC + re-estimation", R, PALETTE["blue_main"], None),
            ("RANSAC, minimal sample", S, PALETTE["blue_secondary"], "//"),
            ("no RANSAC", N, PALETTE["red_strong"], None)]
fig, axs = plt.subplots(1, 2, figsize=(14, 5.2))
rot = [[np.median(v[m]["rot_deg"]) for m in M] for _, v, _, _ in variants]
tra = [[np.nanmedian(v[m]["tran_unit"]) for m in M] for _, v, _, _ in variants]
axs[0].set_yscale("log")
axs[0].set_ylim(1e-2, 80)
make_grouped_bar(axs[0], cats, rot, [v[0] for v in variants], [v[2] for v in variants],
                 hatches=[v[3] for v in variants], log=True, fmt="{:.2f}", fontsize=11)
axs[0].text(2, 1.3e-2, "0\n(GT rotation)", ha="center", va="bottom", fontsize=13)
axs[0].set_ylim(1e-2, 80)
axs[0].set_ylabel("median rotation RPE [°]")
axs[0].set_title("(a) rotation", fontsize=16)
make_grouped_bar(axs[1], cats, tra, [v[0] for v in variants], [v[2] for v in variants],
                 hatches=[v[3] for v in variants], log=False, fmt="{:.2f}", fontsize=11)
axs[1].set_ylim(0, 1.45)
axs[1].set_ylabel("median translation RPE\n(unit vectors)")
axs[1].set_title("(b) translation", fontsize=16)
for a in axs:
    a.tick_params(axis="x", labelsize=14)
handles, labels = axs[0].get_legend_handles_labels()
fig.legend(handles, labels, ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.0), fontsize=15)
finalize_figure(fig, os.path.join(OUT, "fig_summary"), pad=1.0, rect=(0, 0, 1, 0.88))

# ---------------------------------------------------------------- translation error vs motion
fig, ax = plt.subplots(figsize=(7, 5.0))
edges = np.arange(0, 11, 1.0)
for m in M:
    d = R[m]
    step, err = 100 * d["gt_step_m"], d["tran_unit"]
    ok = np.isfinite(err)
    xs, med, lo, hi = [], [], [], []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = ok & (step >= a) & (step < b)
        if sel.sum() >= 20:
            xs.append((a + b) / 2)
            q = np.percentile(err[sel], [25, 50, 75])
            lo.append(q[0]); med.append(q[1]); hi.append(q[2])
    make_trend(ax, np.array(xs), [np.array(med)], [NAME[m]], [COL[m]], lw=2.5)
    ax.plot(xs, med, "o", color=COL[m], ms=5)
ax.set_yscale("log")
ax.set_ylim(0.01, 2)
ax.set_xlim(0, 10)
ax.set_xlabel("GT motion between the two frames [cm]")
ax.set_ylabel("translation RPE (unit vectors)")
ax.legend(fontsize=12.5, loc="lower left")
finalize_figure(fig, os.path.join(OUT, "fig_tran_vs_motion"), pad=1.0)

# ---------------------------------------------------------------- rotation error vs GT rotation between frames
from scipy.spatial.transform import Rotation, Slerp

odom = np.load(os.path.join(os.path.dirname(FRAME), "odom.npz"))["odom"]
slerp = Slerp(odom[:, 0], Rotation.from_quat(odom[:, 4:8]))


def gt_rot_per_pair(d):
    """GT rotation angle [deg] between consecutive processed frames (rows 1..n-1)."""
    r = slerp(d["stamp"])
    return np.degrees(np.linalg.norm((r[:-1].inv() * r[1:]).as_rotvec(), axis=1))


fig, ax = plt.subplots(figsize=(7, 5.0))
edges = np.array([0, 0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0])
lines = []
for m in ("5pt", "8pt", "arun"):
    d = R[m]
    ang, err = gt_rot_per_pair(d), d["rot_deg"][1:]
    xs, med = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = (ang >= a) & (ang < b)
        if sel.sum() >= 20:
            xs.append(np.median(ang[sel]))
            med.append(np.median(err[sel]))
    make_trend(ax, np.array(xs), [np.array(med)], [NAME[m]], [COL[m]], lw=2.5)
    ax.plot(xs, med, "o", color=COL[m], ms=5)
    lo, hi = ang < 0.1, ang > 1.0
    print("%s: median rotation error %.3f deg when GT rotation < 0.1 deg/frame (%d), %.3f deg when > 1 deg/frame (%d)"
          % (m, np.median(err[lo]), lo.sum(), np.median(err[hi]), hi.sum()))
ax.set_yscale("log")
ax.set_ylim(0.01, 2)
ax.set_xlim(0, 2.6)
ax.set_xlabel("GT rotation between the two frames [°]")
ax.set_ylabel("rotation RPE [°]")
ax.legend(fontsize=12.5, loc="lower right")
finalize_figure(fig, os.path.join(OUT, "fig_rot_vs_turn"), pad=1.0)
