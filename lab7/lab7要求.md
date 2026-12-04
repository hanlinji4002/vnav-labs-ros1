# LAB7 要求｜开源 SLAM 系统对比（Docker 版）

> 记录于 2026-12-04。来源：学校作业 PDF（标题「LAB 9」，最高优先级）+ MIT 页面 `https://vnav.mit.edu/labs_2023/lab9/exercises.html`。
> 标记：`[学校]` PDF 原文；`[MIT]` MIT 页面；`[推断]` 根据资料推断。

## 0. 一句话

五道书面题（D4、D5 选做），加上在 Docker 里跑 Kimera-VIO 和 ORB-SLAM3（EuRoC 的 `MH_01_easy`），修好时间戳后用 evo 画两条轨迹、和真值比较；加分题再跑单目直接法 LDSO，三个系统一起对比。PDF 没写截止日期。

## 1. 学校要求（最高优先级）

| # | PDF 原文 | 意思 |
|---|---|---|
| S1 | 标题「LAB 9」 | 学校的 LAB7 = MIT Lab 9 |
| S2 | 「本次实验分为个人与团队两部分进行。」 | 个人部分 + 团队部分 |
| S3 | 「具体内容参考：https://vnav.mit.edu/labs_2023/lab9/」 | 任务内容以 MIT 2023 页面为准 |
| S4 | 「个人部分：Deliverable 1、2、3、4 和 5。其中 4 和 5 是选做。」 | D1–D3 必做，D4、D5 选做；PDF 没给分值 |
| S5 | 「团队部分：按照实验要求进行代码编写，并在实验报告中体现自己的实验结果。」 | 写代码，结果写进报告 |
| S6 | 「1. Docker 安装并构建相关环境 10 分」 | 装 Docker、编译镜像 |
| S7 | 「2. 运行 Kimera 20 分」 | |
| S8 | 「3. 修复 ORB-SLAM3 轨迹文件上的时间戳 10 分」 | |
| S9 | 「4. 使用该工具绘制两条轨迹并分析差异 30 分」 | 用 evo 画 Kimera 和 ORB-SLAM3 两条轨迹 |
| S10 | 「5. 与真实姿态数据进行比较，同时考虑姿态对齐 30 分」 | 对齐到真值后比较 |
| S11 | 「加分题：1. LDSO 运行 5 分；2. Kimera+ORB-SLAM3+LDSO 对比并分析 15 分」 | MIT 的选做 D7 |

PDF 没写报告格式，`[推断]` 和 LAB1–6 一样：可用 ICRA 模板，要能清晰看懂实验结果。

## 2. 本次的额外约定

1. 所有新建的文件都放在虚拟机桌面 `~/Desktop/LAB7/`。
2. 三个系统都用 MIT `lab9` 的 Docker 镜像（不在虚拟机上直接装）。
3. 报告图文并茂。

## 3. 要交什么（默认做法）

| # | 交付物 | 依据 |
|---|---|---|
| 1 | 实验报告 PDF：D1–D5 的回答，团队五项的过程、图、表和分析，加分题 | `[学校]` S4、S5 |
| 2 | 代码（Dockerfile、脚本、参数） | `[学校]` S5 |
| 3 | PDF 没要求现场检查；`[推断]` 准备一套演示脚本，助教要看时一条命令一项 | — |

## 4. 任务清单（来自 MIT 页面）

| # | 内容 | MIT 分值 | 学校分值 |
|---|---|---|---|
| D1 | Spy game：从一个路标 SLAM 问题的信息矩阵稀疏图读出位姿数、路标数、观测关系；预测边缘化第 2 个路标、边缘化过去所有位姿后的 fill-in；哪个变量边缘化后不产生 fill-in；从两张约简相机矩阵的稀疏图推测数据集的场景 | 20 | 未给 |
| D2 | Well-begun is half done：位姿图优化是非凸的，提出比串联里程计更好的初值并说明理由 | 10 | 未给 |
| D3 | 读 ORB-SLAM 论文：每个模块一句话；怎么验证回环；错误回环加进位姿图优化会怎样 | 10 | 未给 |
| D4（选做） | 读 LSD-SLAM 论文：模块；和 ORB-SLAM 的异同；光照变化、遮挡时哪种方法更稳 | +5 | 未给 |
| D5（选做） | 证明路标 SLAM 可以化成只对旋转的优化；说明为什么这个问题反而可能更难解 | +15 | 未给 |
| D6 | Performance Comparison：装 Docker，编译 `orbslam`、`kimera` 镜像，下载 `MH_01_easy`，两个系统都跑完整序列；`fix_timestamps.py` 修时间戳；`evo_traj` 画两条轨迹并评论差异；转换真值后 `--ref data.tum --align` 比较并评论 | 60 | 10 + 20 + 10 + 30 + 30 |
| D7（选做） | LDSO：安装、跑 `MH_01_easy`，和 Kimera、ORB-SLAM3 画在一起（单目没有尺度，用 `--correct_scale`）并评论 | +10 | 5 + 15 |

MIT 原文：不跑完整的 `MH_01_easy` 序列拿不到满分。

## 5. 技术要点

| 话题 | 内容 |
|---|---|
| 数据 | `MH_01_easy`（ASL 格式）：3682 对 752 × 480 双目图像 20 Hz，IMU 200 Hz，36382 个真值状态，181.9 s，80.63 m |
| ORB-SLAM3 输出 | `CameraTrajectory.txt`：TUM 的列，但时间是纳秒 |
| Kimera 输出 | `traj_vio.csv`：EuRoC CSV，纳秒，四元数 `qw` 在前，后面还有速度和 IMU 偏置 |
| evo | 读 TUM 格式 `t x y z qx qy qz qw`，时间单位秒；按时间戳（相差 ≤ 0.01 s）配对后再对齐 |
| LDSO 输出 | `results.txt` 只在整段跑完后写出，列之间空格数不固定（讲义也提醒了） |

- 讲义说 `fix_timestamps.py` 把 ORB-SLAM3 的时间戳"转换成纳秒"，实际是从纳秒转成秒（`timestamps / 1e9`）。
- 讲义里 ETH 的数据下载链接已经失效，用讲义给的 Google Drive 文件夹。
- Kimera 的 Dockerfile 用的 `feature/prerelease` 分支已经删除，要改成 `master`；`master` 改了一个回环参数名。
- 虚拟机是 arm64：两个原版镜像能直接编译；LDSO 用了 x86 的 SSE 指令，要换成 NEON。

## 6. 这台虚拟机的情况和路线

和 LAB3–LAB6 同一台虚拟机（UTM「Ubuntu20」，Ubuntu 20.04.6 arm64，4 核），为本次扩到 8 GB 内存、86 GB 磁盘，装 Docker 28.1.1。

```
~/Desktop/LAB7/
├── lab9/                  MIT lab9 的工作副本 + LDSO；容器输出写到 lab9/output/
├── scripts/               后台运行容器、截图
├── demo/                  给助教检查用的一条命令一项
├── evo_env/               evo 的 Python 虚拟环境
├── report/                报告
└── results/               轨迹、evo 图和统计
~/vnav/data/MH_01_easy/    数据集
```

## 7. 未确认的问题（默认做法写在后面）

1. 截止日期？→ PDF 没写。
2. 要不要现场检查？→ PDF 没写；准备了 `demo/`。
3. 报告格式是否和 LAB1–6 一样？→ 默认 ICRA 模板，英文。
