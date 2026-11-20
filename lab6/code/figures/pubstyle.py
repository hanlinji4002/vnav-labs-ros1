"""Common matplotlib style of the report figures (palette, rcParams, pdf + png export)."""
from dataclasses import dataclass
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PALETTE = {
    "blue_main": "#0F4D92", "blue_secondary": "#3775BA",
    "green_1": "#DDF3DE", "green_2": "#AADCA9", "green_3": "#8BCF8B",
    "red_1": "#F6CFCB", "red_2": "#E9A6A1", "red_strong": "#B64342",
    "neutral": "#CFCECE", "highlight": "#FFD700",
    "teal": "#42949E", "violet": "#9A4D8E",
    "gray_dark": "#4D4D4D",
}


@dataclass(frozen=True)
class FigureStyle:
    font_size: int = 16
    axes_linewidth: float = 2.0
    use_tex: bool = False
    font_family: tuple = ("Arial", "Helvetica", "DejaVu Sans", "sans-serif")


def apply_publication_style(style=None):
    s = style or FigureStyle()
    plt.rcParams.update({
        "font.family": list(s.font_family),
        "font.size": s.font_size,
        "axes.spines.right": False,
        "axes.spines.top": False,
        "axes.linewidth": s.axes_linewidth,
        "xtick.major.width": s.axes_linewidth * 0.8,
        "ytick.major.width": s.axes_linewidth * 0.8,
        "legend.frameon": False,
        "text.usetex": s.use_tex,
        "mathtext.fontset": "dejavusans",
        "svg.fonttype": "none",
        "pdf.fonttype": 42,
        "savefig.facecolor": "white",
    })


def finalize_figure(fig, out_path, formats=("pdf", "png"), dpi=300, pad=2.0, close=True, rect=None, tight_bbox=False):
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    if rect is None:
        fig.tight_layout(pad=pad)
    else:
        fig.tight_layout(pad=pad, rect=rect)
    saved = []
    for fmt in formats:
        p = out.with_suffix("." + fmt)
        if tight_bbox:
            fig.savefig(p, dpi=dpi, bbox_inches="tight", pad_inches=0.05)
        else:
            fig.savefig(p, dpi=dpi)
        saved.append(p)
    if close:
        plt.close(fig)
    print("saved", ", ".join(str(p.name) for p in saved))
    return saved


def make_trend(ax, x, y_series, labels, colors, lw=2.5, band=None, alpha_band=0.18):
    """Lines with an optional (low, high) band per series."""
    for i, (y, lab, c) in enumerate(zip(y_series, labels, colors)):
        ax.plot(x, y, color=c, lw=lw, label=lab)
        if band is not None and band[i] is not None:
            lo, hi = band[i]
            ax.fill_between(x, lo, hi, color=c, alpha=alpha_band, lw=0)


def make_grouped_bar(ax, categories, series, labels, colors, hatches=None, width=0.8, log=False, fmt="{:.2f}",
                     fontsize=12):
    n = len(series)
    x = np.arange(len(categories))
    w = width / n
    for i, (vals, lab, c) in enumerate(zip(series, labels, colors)):
        pos = x - width / 2 + w * (i + 0.5)
        bars = ax.bar(pos, vals, w, color=c, edgecolor="black", linewidth=1.5, label=lab,
                      hatch=None if hatches is None else hatches[i], log=log)
        for b, v in zip(bars, vals):
            if v <= 0 or (log and v <= ax.get_ylim()[0] * 1.01):
                continue
            ax.text(b.get_x() + b.get_width() / 2, v * (1.12 if log else 1.0), fmt.format(v),
                    ha="center", va="bottom", fontsize=fontsize, rotation=0)
    ax.set_xticks(x)
    ax.set_xticklabels(categories)
