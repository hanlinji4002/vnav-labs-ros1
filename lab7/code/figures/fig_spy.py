#!/opt/homebrew/bin/python3.11
"""Deliverable 1: read the handout spy plot, marginalize variables symbolically, draw the three patterns."""
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from matplotlib.colors import ListedColormap

sys.path.insert(0, str(Path(__file__).parent))
from pubstyle import PALETTE, FigureStyle, apply_publication_style, finalize_figure, plt

HERE = Path(__file__).resolve().parent.parent
N_POSE, N_LM = 8, 12
LABELS = [f"$x_{{{i}}}$" for i in range(1, N_POSE + 1)] + [f"$l_{{{i}}}$" for i in range(1, N_LM + 1)]
NAMES = [f"x{i}" for i in range(1, N_POSE + 1)] + [f"l{i}" for i in range(1, N_LM + 1)]


def read_pattern(png):
    """Sample the centre of every cell of the handout figure (grid lines found beforehand)."""
    im = np.array(Image.open(png).convert("L")).astype(float)
    xs = [25, 70, 116, 162, 207, 253, 298, 344, 389, 420, 450, 481, 511, 541, 572, 602, 633, 663, 694, 724, 755]
    ys = [13, 58, 104, 150, 195, 241, 286, 332, 378, 408, 439, 469, 500, 530, 560, 591, 620, 650, 680, 710, 742]
    n = len(xs) - 1
    A = np.zeros((n, n), int)
    for r in range(n):
        for c in range(n):
            A[r, c] = im[ys[r] + 6:ys[r + 1] - 6, xs[c] + 6:xs[c + 1] - 6].mean() < 180
    assert (A == A.T).all()
    return A


def marginalize(A, names, drop):
    """Eliminate the variables in `drop` one by one; return (pattern, names) with 2 marking fill-in."""
    P = A.copy()
    keep = list(range(len(names)))
    for v in drop:
        i = names.index(v)
        nb = [j for j in keep if j != i and P[i, j]]
        for a in nb:
            for b in nb:
                if not P[a, b]:
                    P[a, b] = 2
        keep.remove(i)
    return P[np.ix_(keep, keep)], [names[k] for k in keep], [LABELS[k] for k in keep]


def draw(ax, P, labels, n_pose, title):
    n = len(labels)
    cmap = ListedColormap(["white", PALETTE["gray_dark"], PALETTE["red_strong"]])
    ax.imshow(P, cmap=cmap, vmin=0, vmax=2, interpolation="nearest")
    ax.set_xticks(np.arange(n))
    ax.set_yticks(np.arange(n))
    ax.set_xticklabels(labels, fontsize=11)
    ax.set_yticklabels(labels, fontsize=11)
    ax.xaxis.tick_top()
    ax.set_xticks(np.arange(-0.5, n, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, n, 1), minor=True)
    ax.grid(which="minor", color=PALETTE["neutral"], lw=0.6)
    ax.tick_params(which="both", length=0)
    for s in ax.spines.values():
        s.set_visible(True)
        s.set_linewidth(1.5)
    ax.axhline(n_pose - 0.5, color="black", lw=2.0)   # pose | landmark separator
    ax.axvline(n_pose - 0.5, color="black", lw=2.0)
    ax.set_xlabel(title, fontsize=14, labelpad=10)


def main():
    A = read_pattern(HERE / "data" / "spy_game2.png")
    np.savetxt(HERE / "data" / "spy_pattern.txt", A, fmt="%d")

    # numbers quoted in the report
    PL = A[:N_POSE, N_POSE:]
    print("landmarks per pose:", PL.sum(axis=1).tolist())
    print("poses seeing l2:", [i + 1 for i in range(N_POSE) if PL[i, 1]])
    for v in NAMES:                       # which single elimination creates no fill-in
        P, _, _ = marginalize(A, NAMES, [v])
        print(f"  marginalize {v}: fill-in blocks = {(P == 2).sum() // 2}")

    P2, _, lab2 = marginalize(A, NAMES, ["l2"])
    P3, n3, lab3 = marginalize(A, NAMES, [f"x{i}" for i in range(1, N_POSE)])
    print("after marginalizing past poses, dense set:",
          [n for k, n in enumerate(n3) if P3[k].sum() > 0 and (P3[k] > 0).sum() > 2])

    apply_publication_style(FigureStyle(font_size=13, axes_linewidth=1.5))
    fig, axes = plt.subplots(1, 3, figsize=(17.5, 6.6), gridspec_kw={"width_ratios": [20, 19, 13]})
    draw(axes[0], A, LABELS, N_POSE, "(a) original information matrix")
    draw(axes[1], P2, lab2, N_POSE, "(b) after marginalizing $l_2$")
    draw(axes[2], P3, lab3, 1, "(c) after marginalizing $x_1,\\dots,x_7$")
    handles = [plt.Rectangle((0, 0), 1, 1, fc=PALETTE["gray_dark"], ec="black"),
               plt.Rectangle((0, 0), 1, 1, fc=PALETTE["red_strong"], ec="black")]
    fig.legend(handles, ["non-zero block", "fill-in created by marginalization"], loc="lower center",
               ncol=2, fontsize=13, bbox_to_anchor=(0.5, 0.0))
    finalize_figure(fig, HERE / "figures" / "fig_spy", rect=(0, 0.075, 1, 1), pad=1.2)


if __name__ == "__main__":
    main()
