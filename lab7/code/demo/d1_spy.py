"""D1 演示：从讲义的 spy 图读出稀疏结构，算边缘化产生的 fill-in，弹窗显示三张图（不写任何文件）。
用法：d1_spy.py 显示秒数"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path.home() / "Desktop/LAB7/report/scripts"))
from fig_spy import (HERE, LABELS, N_POSE, NAMES, PALETTE, draw, marginalize,   # noqa: E402
                     plt, read_pattern)

plt.switch_backend("TkAgg")                             # pubstyle 设成了 Agg，这里要弹窗

A = read_pattern(HERE / "data" / "spy_game2.png")      # 逐格读讲义的图
PL = A[:N_POSE, N_POSE:]                                # 位姿-路标块
lm = lambda row: [f"l{j + 1}" for j in range(PL.shape[1]) if row[j]]
fill = lambda P, n: [(n[a], n[b]) for a in range(len(n)) for b in range(a + 1, len(n)) if P[a, b] == 2]

print(f"1) 位姿 {N_POSE} 个（位姿块是三对角：只和前后相连，即里程计链）")
print(f"2) 路标 {A.shape[0] - N_POSE} 个")
print(f"3) 当前位姿 x8 看到 {PL[-1].sum()} 个路标：{', '.join(lm(PL[-1]))}")
print(f"4) 每个位姿看到的路标数 {PL.sum(1).tolist()}，最多的是 x8")
print(f"5) 看到 l2 的位姿：{', '.join(f'x{i + 1}' for i in range(N_POSE) if PL[i, 1])}")
P2, n2, lab2 = marginalize(A, NAMES, ["l2"])
print(f"6) 边缘化 l2 新增的块：{fill(P2, n2)}")
P3, n3, lab3 = marginalize(A, NAMES, [f"x{i}" for i in range(1, N_POSE)])
dense = [n for k, n in enumerate(n3) if (P3[k] > 0).sum() > 2]
print(f"7) 边缘化 x1..x7 后连成稠密块的：{', '.join(dense)}")
nofill = [v for v in NAMES if not fill(*marginalize(A, NAMES, [v])[:2])]
print(f"8) 单独边缘化不产生 fill-in 的变量：{', '.join(nofill)}")
print("9) 左图约 100 个位姿、几乎全连：在小房间里反复看同一处；"
      "右图约 850 个位姿、窄带加少量离带点：探索大楼，有几次回环")

fig, axes = plt.subplots(1, 3, figsize=(11.6, 5.4), gridspec_kw={"width_ratios": [20, 19, 13]})
draw(axes[0], A, LABELS, N_POSE, "(a) original")
draw(axes[1], P2, lab2, N_POSE, "(b) marginalize $l_2$")
draw(axes[2], P3, lab3, 1, "(c) marginalize $x_1..x_7$")
for ax in axes:
    ax.tick_params(labelsize=7)
fig.suptitle("D1 spy game   grey: non-zero   red: fill-in", fontsize=11)
fig.tight_layout()
t = fig.canvas.new_timer(interval=int(float(sys.argv[1]) * 1000))   # 到时间自动关
t.add_callback(plt.close, fig)
t.start()
plt.show()
