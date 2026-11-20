# LAB6 代码：两视图相对位姿估计（ROS 1 Noetic）

环境：Ubuntu 20.04 arm64（UTM 虚拟机）+ ROS 1 Noetic。起始代码是 MIT `VNAV-labs` 标签 `VNAV2021` 的 `lab6`（包名 `lab_6`），位姿算法用 OpenGV（`ethz-asl/opengv` master）。

## 目录

| 路径 | 内容 |
|---|---|
| `lab_6/` | 补全的 D3–D5：5 点、8 点、2 点（已知旋转）、Arun 3 点，都可带或不带 RANSAC；RPE 计算和日志 |
| `lab_5/` | LAB5 的特征跟踪器（`lab_6` 用其中的 SIFT 匹配）；比 `lab5/code/lab_5` 多一个 `figures` 参数，`lab_6` 用它关掉 LAB5 的窗口 |
| `dependencies/glog_catkin/` | 同 LAB4、LAB5：只导出系统的 glog，另外导出 gflags（`lab_6` 直接用 `DEFINE_bool` 等） |
| `dependencies/opencv3_catkin/` | 同 LAB5：系统 OpenCV 4.2 + 补编的 SIFT、SURF、BRIEF |
| `dependencies/eigen_catkin/` | 新加：只导出系统的 Eigen3（原版从 GitHub 下载 Eigen） |
| `env.sh` | `source` 它：Noetic + 工作区，ROS 日志写到桌面 |
| `scripts/` | 下载转换数据、给 OpenGV 打补丁、批量运行、画图、D1/D2 数值验证 |
| `checks/` | 约定和数据的检查程序（见下） |
| `demo/` | 给助教检查：一条命令一个 Deliverable |
| `figures/` | 报告里的数据图（`results/figures/fig_*.png`） |

OpenGV 源码不在这里：`scripts/download_lab6.sh opengv` 下载，`scripts/patch_opengv.py` 打补丁。

## 相对 MIT 原版的改动

1. `pose_estimation.cpp`：
   - D3：`calibrateKeypoints` 得到两帧的单位方向向量（上一帧是 `f1`，当前帧是 `f2`），OpenGV 返回的就是当前相机在上一帧相机里的位姿 `T^{t-1}_t`。
   - D4：`CentralRelativePoseSacProblem`（`NISTER`、`EIGHTPT`）和 `TranslationOnlySacProblem`（旋转取真值）。内点阈值约 1 像素（`1 - cos(atan(1 px / f))`），RANSAC 最多 1000 次、99 % 置信度自适应停止。
   - D5：深度是 z 坐标，把方向向量缩放成 3D 点；没有有效深度的点跳过；`PointCloudSacProblem`，内点阈值 5 cm。
   - RANSAC 之后在全部内点上重新估计（`refine`，默认开）：5 点、8 点用 OpenGV 的非线性优化；2 点固定旋转、对平移做最小二乘（OpenGV 的优化会连旋转一起改）；Arun 在全部内点上再算一次。只用最好的最小样本时，Arun 的旋转误差中位数是 0.19°，重新估计后是 0.058°。
   - 不带 RANSAC（选做）：5 点、8 点对全部匹配求解，再用给的 `extractPose`（OpenCV `recoverPose`）挑解。OpenGV 的本质矩阵满足 `f1ᵀ E f2 = 0`，OpenCV 要的是 `f2ᵀ E f1 = 0` 并返回反方向的位姿，所以先转置 E、再把结果取逆（`checks/convention_check.cpp` 在合成数据上验证过）。2 点用全部匹配的最小二乘，Arun 用全部点。
   - `evaluateRPE`：旋转误差是弦距离 `‖R_gt − R_est‖_F`，同时换算成角度；平移误差是单位向量之差，Arun 另外给出米。每帧写一行 CSV（`--log_file`）。
   - 真值：原版直接用最新一条 odom。图像订阅只留最新一帧、处理一帧又比两帧间隔长，最新 odom 可能晚于图像，所以缓存最近 5 s 的相机位姿，在图像时间戳上插值（位置线性、姿态 slerp）。
   - 第一帧只保存、不估计（原版拿第一帧和它自己比，上一帧真值还是全零四元数）。
   - 去掉重复的匹配对：SIFT 会在同一位置放几个方向不同的关键点，每帧约 340 对匹配里有 39 对完全相同；RANSAC 抽到两对相同的点时样本退化。
   - 自己的匹配窗口：线段从上一帧位置画到当前位置，绿色是估计用到的（RANSAC 内点），红色是剔除的；可以把某一时刻的图存下来（`save_view`、`save_view_stamp`）。LAB5 的窗口关掉（不然每帧等按键）。
2. launch：
   - 加了 `pose_estimator`、`use_ransac`、`refine`、`log_file`、`rate`、`rviz`、`show_matches`、`play_args`（如 `"-u 30"` 只放 30 s）等参数；rosbag 节点设为 `required`，播完 launch 就结束。
   - 虚拟机没有 `xterm`，播放的 `launch-prefix` 改成参数 `play_prefix`（默认空）。
   - 开 RViz 时加一个 `world → map` 的静态 TF，RViz 不再报 `world` 坐标系不存在。
3. OpenGV（`scripts/patch_opengv.py`）：
   - `ethz-asl/opengv` 要 `catkin_simple`（没装），改成普通 catkin，只编库、不编测试程序。
   - `src/math/Sturm.cpp` 的牛顿迭代 `while( !converged )` 在系数是 NaN（退化样本）时永远不结束，加了 100 次上限。

## 搭建

脚本里的路径按虚拟机上的布局 `~/Desktop/LAB6/` 写：

```
~/Desktop/LAB6/
├── env.sh
├── scripts/  checks/  demo/
├── vnav_ws/src/      lab_6, lab_5, opengv, dependencies
├── downloads/        office_ros1.bag
└── results/          logs/, figures/, stats.md
```

1. 依赖：ROS Noetic 自带 OpenCV 4.2、`cv_bridge`、`image_transport`、`tf_conversions`；另外要 `libgoogle-glog-dev`（LAB4 已装，带 gflags）、`libeigen3-dev`。
2. OpenGV：在 Mac 上 `scripts/download_lab6.sh opengv`，传到虚拟机后解压到 `vnav_ws/src/opengv`，再 `python3 scripts/patch_opengv.py vnav_ws/src/opengv`。
3. 数据：`scripts/download_lab6.sh data` 在 Mac 上运行：下载 8.6 GB 的 zip，解压出 20.4 GB 的 ROS 2 bag，用 rosbags 0.11.9（要 Python ≥ 3.10，所以在 Mac 上）只转 6 个话题，得到 8.8 GB 的 `office_ros1.bag`，检查虚拟机空间后 `scp` 过去。Google Drive 人多时只返回 "Quota exceeded" 网页：可以先「制作副本」到自己的云端硬盘，用浏览器下载到 `~/Downloads`（脚本按大小认 zip），或者 `ID=<副本 ID>`。
4. 编译：`cd vnav_ws && catkin init && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release && catkin build`（6 个包，OpenGV 在 `-j2` 下约 1 分钟）。

## 运行

```
source ~/Desktop/LAB6/env.sh
roslaunch lab_6 video_tracking.launch pose_estimator:=0                      # 0: 5 点，1: 8 点，2: 2 点，3: Arun
roslaunch lab_6 video_tracking.launch pose_estimator:=3 use_ransac:=false    # 不带 RANSAC
```

RViz 里绿色箭头是真值相机位姿，黄色是"上一帧真值 + 本帧估计的相对位姿"（2D-2D 的平移按真值缩放，和原版一样）。bag 按实际速度播放，SIFT 处理不过来时跳帧，相邻两次估计约隔 0.1 s。

## 脚本

| 脚本 | 作用 |
|---|---|
| `scripts/download_lab6.sh opengv\|data` | Mac 上下载 OpenGV 源码 / 数据集并转换，传到虚拟机（可重复运行） |
| `scripts/patch_opengv.py <opengv 目录>` | OpenGV 补丁（见上） |
| `scripts/run_method.sh <名字> <0-3> <true\|false> [倍率] [launch 参数…]` | 无界面跑一种方法，日志写到 `results/logs/<名字>.csv` |
| `scripts/run_all.sh` | 4 种方法 × 带/不带 RANSAC + 4 组不重新估计的对照，再画图，约 50 分钟 |
| `scripts/plot_rpe.py` | 误差随时间的图（`results/figures`）和统计表 `results/stats.md` |
| `scripts/inspect_bag.py <bag>` | 打印内参、图像格式、时间戳、深度范围 |
| `scripts/verify_math.py` | D1 / D2 的数值验证 |
| `scripts/common.sh` | 公共环境：独立 ROS master（端口 11316），显示到虚拟机桌面 |
| `checks/convention_check.cpp` | 合成数据：OpenGV 各问题返回的位姿方向、本质矩阵和 OpenCV 的约定 |
| `checks/check_depth.py <bag>` | 用真值把一帧深度变换到 0.15 s 后的一帧：深度当 z 坐标时差 4.9 mm，当射线距离时差 25.8 mm |
| `checks/check_dups.py <bag>` | bag 里有没有重复的图像（没有） |
| `checks/check_turns.py <bag> <csv>` | 旋转误差和两帧间真值转角的关系 |
| `figures/make_figures.py <logs> <frame.npz> <输出目录>` | 报告的数据图（`dump_frame.py`、`dump_odom.py` 先从 bag 导出一帧图像和里程计） |

## 演示（给助教检查）

| 命令 | 内容 |
|---|---|
| `demo/D1.sh`、`demo/D2.sh` | 书面题答案 + 数值验证 |
| `demo/D3.sh` | bag 的 `camera_info` 和代码里的内参对照，`calibrateKeypoints` 的代码和调用位置 |
| `demo/D4.sh [5pt\|8pt\|2pt] [ransac\|noransac]` | RViz + 匹配窗口，约 4 分钟；结束时打印这次的误差统计和完整结果的那一行 |
| `demo/D5.sh [ransac\|noransac]` | 同上，Arun |
| `demo/plots.sh` | 统计表 + 打开所有误差图 |

Ctrl-C 会关掉所有窗口和这次启动的 ROS master（端口 11318）。
