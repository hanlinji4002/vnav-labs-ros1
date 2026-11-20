#!/usr/bin/env python3
"""RPE plots and statistics from results/logs/<method>.csv (written by pose_estimation --log_file)."""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

L = os.environ.get('LAB6_RESULTS', os.path.expanduser('~/Desktop/LAB6/results'))
G, F = L + '/logs', L + '/figures'
NAMES = {'5pt': "5-point (Nister)", '8pt': "8-point (Longuet-Higgins)",
         '2pt': "2-point (known R)", 'arun': "3-point (Arun, 3D-3D)"}
COLORS = {'5pt': 'tab:blue', '8pt': 'tab:orange', '2pt': 'tab:green', 'arun': 'tab:red'}
# matplotlib >= 3.3 renamed linthreshy to linthresh
SYMLOG_KW = 'linthresh' if tuple(int(x) for x in matplotlib.__version__.split('.')[:2]) >= (3, 3) else 'linthreshy'
WIN = 11  # rolling median over ~1 s (about 11 processed frames per second)


def load(path):
    if not os.path.exists(path):
        return None
    d = np.genfromtxt(path, delimiter=',', names=True)
    return d if d.size > 1 else None


runs = {m + s: load('%s/%s%s.csv' % (G, m, s)) for m in NAMES for s in ('_ransac', '_noransac')}
t0 = min(d['stamp'][0] for d in runs.values() if d is not None)


def rolling_median(y):
    h = WIN // 2
    return np.array([np.nanmedian(y[max(0, i - h):i + h + 1]) for i in range(len(y))])


def deg2chord(a):
    return 2 * np.sqrt(2) * np.sin(np.radians(a) / 2)


def plot_err(ax, d, col, color, label):
    t = d['stamp'] - t0
    ax.plot(t, d[col], lw=0.4, color=color, alpha=0.25)
    ax.plot(t, rolling_median(d[col]), lw=1.4, color=color, label=label + ' (1 s median)')


def ref_lines(ax, levels):
    for y, txt in levels:
        ax.axhline(y, color='k', ls='--', lw=0.8)
        ax.text(1.0, y, ' ' + txt, transform=ax.get_yaxis_transform(), va='center', fontsize=8)


def gt_panel(ax, d):
    ax.plot(d['stamp'] - t0, 100 * d['gt_step_m'], lw=0.6, color='gray')
    ax.set_ylabel('GT motion\nper frame [cm]')
    ax.set_xlabel('time [s]')
    ax.grid(alpha=0.3)


def save(fig, name):
    fig.tight_layout()
    fig.savefig('%s/%s.png' % (F, name), dpi=150)
    plt.close(fig)
    print('saved', name)


for suffix, tag in (('_ransac', 'RANSAC'), ('_noransac', 'no RANSAC')):
    keys = [m for m in ('5pt', '8pt', '2pt') if runs.get(m + suffix) is not None]
    if not keys:
        continue
    # 2D-2D rotation (3 lines)
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(10, 5.2), sharex=True, gridspec_kw={'height_ratios': [3, 1]})
    for m in keys:
        plot_err(ax, runs[m + suffix], 'rot_err', COLORS[m], NAMES[m])
    ax.set_yscale('symlog', **{SYMLOG_KW: 1e-4})
    ax.set_ylim(0, 0.2)
    ref_lines(ax, [(deg2chord(1), '1 deg'), (deg2chord(0.1), '0.1 deg')])
    ax.set_ylabel(r'rotation RPE  $\|R_{gt}-R_{est}\|_F$')
    ax.set_title('Relative rotation error, 2D-2D methods with %s (2-point uses the GT rotation: 0)' % tag)
    ax.grid(alpha=0.3)
    ax.legend(loc='upper left', fontsize=8)
    gt_panel(ax2, runs[keys[0] + suffix])
    save(fig, 'rot_2d' + suffix)

    # 2D-2D translation (3 lines)
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(10, 5.2), sharex=True, gridspec_kw={'height_ratios': [3, 1]})
    for m in keys:
        plot_err(ax, runs[m + suffix], 'tran_unit', COLORS[m], NAMES[m])
    ax.set_yscale('log')
    ax.set_ylim(1e-3, 2.5)
    ref_lines(ax, [(0.5, '0.5'), (0.1, '0.1')])
    ax.set_ylabel('translation RPE\n(unit vectors, 0..2)')
    ax.set_title('Relative translation error, 2D-2D methods with %s' % tag)
    ax.grid(alpha=0.3)
    ax.legend(loc='lower left', fontsize=8)
    gt_panel(ax2, runs[keys[0] + suffix])
    save(fig, 'tran_2d' + suffix)

    # Arun 3D-3D: rotation, unit translation, metric translation
    d = runs.get('arun' + suffix)
    if d is not None:
        fig, axs = plt.subplots(4, 1, figsize=(10, 8.5), sharex=True, gridspec_kw={'height_ratios': [3, 3, 3, 1.5]})
        plot_err(axs[0], d, 'rot_err', COLORS['arun'], NAMES['arun'])
        axs[0].set_yscale('log')
        ref_lines(axs[0], [(deg2chord(1), '1 deg'), (deg2chord(0.1), '0.1 deg')])
        axs[0].set_ylabel(r'rotation RPE' '\n' r'$\|R_{gt}-R_{est}\|_F$')
        plot_err(axs[1], d, 'tran_unit', COLORS['arun'], NAMES['arun'])
        axs[1].set_yscale('log')
        ref_lines(axs[1], [(0.1, '0.1')])
        axs[1].set_ylabel('translation RPE\n(unit vectors)')
        plot_err(axs[2], d, 'tran_m', COLORS['arun'], NAMES['arun'])
        axs[2].set_yscale('log')
        axs[2].set_ylabel('translation RPE [m]')
        for a in axs[:3]:
            a.grid(alpha=0.3)
        axs[0].legend(loc='upper left', fontsize=8)
        axs[0].set_title('Arun 3-point (3D-3D) with %s' % tag)
        gt_panel(axs[3], d)
        save(fig, 'arun' + suffix)

# Statistics table (also the first RANSAC runs without the inlier re-fit, if kept)
extra = {k + ' (minimal sample)': load('%s/minimal_sample/%s.csv' % (G, k)) for k in runs if k.endswith('_ransac')}
rows = ['| method | frames | inlier ratio | rot median [deg] | rot < 1 deg | rot < 0.1 deg '
        '| tran median (unit) | tran < 0.5 | tran < 0.1 | tran median [m] | estimator ms |',
        '|' + '---|' * 11]
for k, d in list(runs.items()) + list(extra.items()):
    if d is None:
        continue
    deg = d['rot_deg']
    tu = d['tran_unit'][np.isfinite(d['tran_unit'])]
    rows.append('| %s | %d | %.2f | %.3f | %.0f %% | %.0f %% | %.3f | %.0f %% | %.0f %% | %.4f | %.1f |' % (
        k, len(d), np.median(d['inliers'] / np.maximum(d['matches'], 1)), np.median(deg),
        100 * np.mean(deg < 1), 100 * np.mean(deg < 0.1), np.median(tu), 100 * np.mean(tu < 0.5),
        100 * np.mean(tu < 0.1), np.median(d['tran_m']), np.median(d['est_ms'])))
open(L + '/stats.md', 'w').write('\n'.join(rows) + '\n')
print('\n'.join(rows))
