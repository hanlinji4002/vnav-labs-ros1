#!/opt/homebrew/bin/python3.11
"""Team part: read the evo result archives, write sections/values.tex and the error figure."""
import io
import json
import sys
import zipfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from pubstyle import PALETTE, FigureStyle, apply_publication_style, finalize_figure, plt

HERE = Path(__file__).resolve().parent.parent
RES = HERE.parent / "results"
T0 = 1403636579.763555584          # stamp of the first camera image of MH_01_easy

# key, label, colour, trajectory file, APE archive (alignment used for the comparison)
SYSTEMS = [("Kim", "Kimera-VIO", PALETTE["blue_main"], "kimera.txt", "ape_kimera_aligned.zip"),
           ("Orb", "ORB-SLAM3", PALETTE["red_strong"], "orb_slam3.txt", "ape_orb_slam3_aligned.zip"),
           ("Ldso", "LDSO", PALETTE["teal"], "ldso.txt", "ape_ldso_sim3.zip")]


def load_zip(path):
    with zipfile.ZipFile(path) as f:
        stats = json.load(f.open("stats.json"))
        arr = {n[:-4]: np.load(io.BytesIO(f.read(n))) for n in f.namelist() if n.endswith(".npy")}
    return stats, arr


def traj_info(path):
    d = np.loadtxt(path)
    return len(d), np.linalg.norm(np.diff(d[:, 1:4], axis=0), axis=1).sum(), d[-1, 0] - d[0, 0], d[0, 0] - T0


def main():
    vals = {}
    n, length, dur, _ = traj_info(RES / "traj" / "data.tum")
    vals.update({"posesGt": f"{n}", "lenGt": f"{length:.2f}", "durGt": f"{dur:.1f}"})

    present = []
    for key, label, color, tfile, zfile in SYSTEMS:
        if not (RES / "stats" / zfile).exists():
            continue
        stats, arr = load_zip(RES / "stats" / zfile)
        present.append((key, label, color, stats, arr))
        n, length, dur, start = traj_info(RES / "traj" / tfile)
        vals.update({f"poses{key}": f"{n}", f"len{key}": f"{length:.2f}", f"dur{key}": f"{dur:.1f}",
                     f"start{key}": f"{start:.2f}", f"pairs{key}": f"{len(arr['error_array'])}"})
        for s in ("rmse", "mean", "median", "std", "min", "max"):
            vals[f"ape{key}{s.capitalize()}"] = f"{stats[s]:.3f}"
        vals[f"ape{key}RmseCm"] = f"{100 * stats['rmse']:.1f}"
        # where the error is largest: first 45 s (take-off phase) against the rest
        t = arr["timestamps"] - T0
        e = arr["error_array"]
        vals[f"ape{key}Early"] = f"{np.sqrt((e[t < 45] ** 2).mean()):.3f}"
        vals[f"ape{key}Late"] = f"{np.sqrt((e[t >= 45] ** 2).mean()):.3f}"
        for tag, name in (("Raw", "raw"), ("Rpe", None)):
            z = RES / "stats" / (f"ape_{Path(tfile).stem}_raw.zip" if name else f"rpe_{Path(tfile).stem}_1m.zip")
            if z.exists():
                st, _ = load_zip(z)
                vals[f"{tag.lower()}{key}Rmse"] = f"{st['rmse']:.3f}"
                vals[f"{tag.lower()}{key}Max"] = f"{st['max']:.3f}"
        stem = Path(tfile).stem
        for tag, z in (("sim", f"ape_{stem}_sim3.zip"), ("se", f"ape_{stem}_se3.zip")):   # other alignment
            if z != zfile and (RES / "stats" / z).exists():
                st, _ = load_zip(RES / "stats" / z)
                vals[f"{tag}{key}Rmse"] = f"{st['rmse']:.3f}"
                vals[f"{tag}{key}Max"] = f"{st['max']:.3f}"
        if "alignment_transformation_sim3" in arr:
            T = arr["alignment_transformation_sim3"]
            s = np.cbrt(np.linalg.det(T[:3, :3]))
            ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3] / s) - 1) / 2, -1, 1)))
            vals[f"align{key}Angle"] = f"{ang:.1f}"
            vals[f"align{key}Shift"] = f"{np.linalg.norm(T[:3, 3]):.2f}"
            vals[f"align{key}Scale"] = f"{s:.3f}"
            vals[f"len{key}Scaled"] = f"{length * s:.2f}"

    out = ["% written by scripts/make_results.py from the evo result archives -- do not edit"]
    out += [f"\\newcommand{{\\{k}}}{{{v}}}" for k, v in sorted(vals.items())]
    (HERE / "sections" / "values.tex").write_text("\n".join(out) + "\n")
    for k, v in sorted(vals.items()):
        print(f"{k:18s} {v}")

    # ---- figure: APE over time and summary statistics -------------------------------------
    apply_publication_style(FigureStyle(font_size=15, axes_linewidth=1.8))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 4.8), gridspec_kw={"width_ratios": [1.9, 1]})
    for key, label, color, stats, arr in present:
        ax1.plot(arr["timestamps"] - T0, 100 * arr["error_array"], color=color, lw=2.2,
                 label=label + (" (scale corrected)" if key == "Ldso" else ""))
    ax1.set_xlabel("time since the first image (s)")
    ax1.set_ylabel("absolute position error (cm)")
    ax1.set_xlim(0, 185)
    ax1.set_ylim(0, None)
    ax1.legend(loc="upper center", ncol=len(present), fontsize=13, columnspacing=1.2, handlelength=1.6)

    names = ["RMSE", "mean", "median", "max"]
    w = 0.8 / len(present)
    x = np.arange(len(names))
    for i, (key, label, color, stats, arr) in enumerate(present):
        v = [100 * stats[s] for s in ("rmse", "mean", "median", "max")]
        bars = ax2.bar(x - 0.4 + w * (i + 0.5), v, w, color=color, edgecolor="black", linewidth=1.5, label=label)
        for b, val in zip(bars, v):
            ax2.text(b.get_x() + b.get_width() / 2, val + 0.6, f"{val:.1f}", ha="center", va="bottom",
                     fontsize=11 if len(present) < 3 else 9.5)
    ax2.set_xticks(x)
    ax2.set_xticklabels(names)
    ax2.set_ylabel("error (cm)")
    ax2.set_ylim(0, ax2.get_ylim()[1] * 1.12)
    finalize_figure(fig, HERE / "figures" / "fig_ape", pad=1.5)


if __name__ == "__main__":
    main()
