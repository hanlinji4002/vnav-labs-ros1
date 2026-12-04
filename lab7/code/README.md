# LAB7 代码：开源 SLAM 系统对比（Docker）

环境：Ubuntu 20.04 arm64（UTM 虚拟机，4 核、8 GB 内存、86 GB 磁盘）+ Docker 28.1.1。起始代码是 MIT `VNAV-labs` 仓库的 `lab9`（学校的 LAB7 = MIT Lab 9）。数据是 EuRoC 的 `MH_01_easy`，三个系统都在容器里跑，窗口开在虚拟机桌面上；轨迹用 evo 评估。

## 目录

| 路径 | 内容 |
|---|---|
| `lab9/` | MIT `lab9` 的工作副本：三个 Dockerfile、启动脚本、Kimera 参数、ORB-SLAM3 补丁、时间戳转换脚本 |
| `lab9/Dockerfile_LDSO`、`lab9/ldso/SSE2NEON.h`、`lab9/run_ldso.sh`、`lab9/fix_ldso.py` | 新加的：加分题 LDSO 的镜像、arm64 补丁、启动命令、结果文件格式修正 |
| `scripts/` | 后台运行容器、跑 LDSO、截图的辅助脚本 |
| `demo/` | 给助教检查：按学校 PDF 的条目，一条命令一项，每个 10 秒内结束 |
| `figures/` | 报告里的图（`results/figures/`）：spy 图、误差图、截图裁剪 |

## 相对 MIT 原版的改动

1. `Dockerfile_KIMERA`：原版克隆 Kimera-VIO 的 `feature/prerelease` 分支，这个分支已经删除（内容已合并进 `master`），改成克隆 `master`。
2. `params/LcdParams.yaml`：`master` 把回环参数 `use_pnp_pose_recovery` 改名为 `pose_recovery_type`。用原来的参数文件，程序启动时报 "Missing parameter: pose_recovery_type" 退出；只改了这一个键名。这个参数属于回环模块，本实验回环是关掉的，不影响结果。
3. 新加 LDSO（加分题）：
   - `Dockerfile_LDSO` 建在 `orbslam` 镜像上（复用里面的 OpenCV 4.4、Pangolin 0.6、Eigen、Boost），只补装 glog、SuiteSparse、libzip，然后按 LDSO 自带 `make_project.sh` 的三步编译 DBoW3、g2o 和 LDSO；DBoW3 里 x86 专用的 SSE/MMX 开关关掉。
   - LDSO 用了 6 个 x86 SSE 指令（四个 float 的 load、store、set、加、减、乘），在其他处理器上会包含一个仓库里没有的 `SSE2NEON.h`。`ldso/SSE2NEON.h` 把这 6 个调用换成对应的 NEON 指令；另外加了 `-fsigned-char`（ARM 上 `char` 默认无符号）。
   - `run_ldso.sh` 是讲义里的命令，换成容器里的数据集和输出路径。
   - `fix_ldso.py`：LDSO 的 `results.txt` 列之间空格数不固定，evo 读不了，改写成单空格的 TUM 格式（时间已经是秒）。
4. 其余文件（`Dockerfile_ORBSLAM3`、`run_docker.sh`、`run_kimera.sh`、`run_orbslam.sh`、`orb_slam.patch`、`fix_timestamps.py`、其余参数）和原版相同。

两个原版镜像在 arm64 上不用改源码就能编译：`orbslam` 8.5 分钟、4.87 GB，`kimera` 17 分钟、2.55 GB，`ldso` 1.7 分钟、5.13 GB。

## 搭建

脚本里的路径按虚拟机上的布局写：

```
~/Desktop/LAB7/
├── lab9/          本目录的 lab9/（容器输出写到 lab9/output/）
├── scripts/  demo/
├── evo_env/       evo 的 Python 虚拟环境
├── report/        scripts/ = 本目录的 figures/，data/ 放讲义的两张 spy 图
└── results/       traj/、evo_plots/、stats/
~/vnav/data/MH_01_easy/mav0/   数据集（run_docker.sh 把 ~/vnav/data 挂到容器的 /datasets）
```

1. 虚拟机：原来 40 GB 磁盘、4 GB 内存不够（两个原版镜像约 7.7 GB，编译 GTSAM、ORB-SLAM3 时 4 个并行任务要 4 GB 以上内存），扩到 86 GB、8 GB。
2. Docker：按讲义的 "Install using the repository" 装 `docker-ce`、`docker-ce-cli`、`containerd.io`、`docker-buildx-plugin`（focal、arm64），用国内镜像源下载。把用户加进 `docker` 组后可以不加 `sudo`（`run_docker.sh` 原样保留了 `sudo`）。
3. 镜像（依次编译，`ldso` 依赖 `orbslam`）：
   ```
   cd ~/Desktop/LAB7/lab9
   docker build -f- -t orbslam:latest . < Dockerfile_ORBSLAM3
   docker build -f- -t kimera:latest . < Dockerfile_KIMERA
   docker build -f Dockerfile_LDSO -t ldso:latest .
   ```
4. 数据：讲义给的 ETH 下载链接已经失效，从讲义的 Google Drive 文件夹下载 `MH_01_easy`（ASL 格式），解压到 `~/vnav/data/MH_01_easy`。
5. evo：`python3 -m venv ~/Desktop/LAB7/evo_env && ~/Desktop/LAB7/evo_env/bin/pip install evo`（用虚拟环境，免得 pip 的 numpy 盖掉 ROS 的 numpy）。

## 运行

```
cd ~/Desktop/LAB7/lab9
./run_docker.sh orbslam:latest    # ORB-SLAM3 双目+IMU，实时回放约 3 分钟，结束时写 output/orbslam/CameraTrajectory.txt
./run_docker.sh kimera:latest     # Kimera-VIO，约 32 秒，写 output/kimera/traj_vio.csv
../scripts/ldso_run.sh            # LDSO 单目，约 6 分钟；看图窗口不会自己退出，写出 results.txt 后脚本停掉容器
```

`scripts/run_bg.sh orbslam|kimera` 和 `run_docker.sh` 是同一条 `docker run`，只是不带 `sudo`、`-it`，可以在后台跑（`OUT=<目录>` 换输出位置）。

## 评估

先转换格式（在 `lab9/` 里）：

```
evo_traj euroc ~/vnav/data/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv --save_as_tum   # 真值 -> data.tum
python3 fix_timestamps.py                                                 # ORB-SLAM3 纳秒 -> 秒；Kimera EuRoC CSV -> TUM
python3 fix_ldso.py output/ldso/results.txt output/ldso/ldso.txt          # LDSO 改成标准 TUM
python3 fix_ldso.py output/ldso/results.txt.noloop output/ldso/ldso_noloop.txt   # 回环优化之前的轨迹
```

再在放着 `data.tum`、`kimera.txt`、`orb_slam3.txt`、`ldso.txt` 的目录里比较：

```
evo_traj tum kimera.txt orb_slam3.txt --plot                                # 团队 4：两条轨迹（不对齐）
evo_traj tum kimera.txt orb_slam3.txt --ref data.tum --plot --align         # 团队 5：SE(3) 对齐到真值
evo_ape tum data.tum kimera.txt                                             # 绝对误差，不对齐
evo_ape tum data.tum kimera.txt -a                                          # 绝对误差，SE(3) 对齐
evo_rpe tum data.tum kimera.txt -a --delta 1 --delta_unit m --all_pairs    # 每 1 m 的相对误差
evo_ape tum data.tum ldso.txt -as                                           # LDSO：Sim(3) 对齐（校正尺度）
evo_traj tum kimera.txt orb_slam3.txt ldso.txt --ref data.tum --plot --plot_mode xy --align --correct_scale   # 加分 2
```

其他系统换文件名即可。加 `--save_plot <文件>`、`--save_results <zip>` 把图和统计存下来，`figures/make_results.py` 读这些结果包画误差图。

## 脚本

| 脚本 | 作用 |
|---|---|
| `scripts/run_bg.sh orbslam\|kimera` | 后台运行容器（同 `run_docker.sh`） |
| `scripts/ldso_run.sh` | 运行 LDSO，每 15 秒截一张图，写出结果后停掉容器 |
| `scripts/orb_shots.sh` | 为截图再跑一次 ORB-SLAM3，地图窗口切到跟随相机、俯视 |
| `scripts/docker_shot.sh` | 在桌面开一个终端显示 Docker 版本、镜像、hello-world，并截图 |
| `scripts/shot.sh <名字>` | 截整个虚拟机桌面 |
| `scripts/raise.sh <标题>` | 把标题含这几个字的窗口提到最前（GNOME Shell 3.36） |
| `scripts/click.py x y` | 用 XTest 在桌面上点一下 |
| `figures/fig_spy.py` | D1：逐格读讲义的 spy 图，模拟边缘化，画三张矩阵图 |
| `figures/make_results.py` | 从 evo 结果包写报告里的数值和误差图 |
| `figures/make_shots.py` | 把桌面截图裁到程序窗口 |

## 演示（`demo/`）

每个脚本 10 秒内结束：三个 SLAM 程序各跑 10 秒（容器到时间自动删掉），evo 的图弹窗 10 秒后自动关掉；输出只写到 `/tmp/lab7_demo`，不动正式结果。在虚拟机终端里直接运行，或在 Mac 上 `ssh -t <虚拟机> '~/Desktop/LAB7/demo/<脚本>'`。

| 脚本 | 对应学校 PDF 的条目 |
|---|---|
| `t1_docker.sh` | 团队 1. Docker 安装并构建相关环境 |
| `t2_kimera.sh` | 团队 2. 运行 Kimera |
| `t2b_orbslam.sh` | 运行 ORB-SLAM3（第 3、4 项用它的轨迹） |
| `t3_timestamps.sh` | 团队 3. 修复 ORB-SLAM3 轨迹文件上的时间戳 |
| `t4_two_traj.sh` | 团队 4. 使用该工具绘制两条轨迹并分析差异 |
| `t5_ground_truth.sh` | 团队 5. 与真实姿态数据进行比较，同时考虑姿态对齐 |
| `b1_ldso.sh` | 加分 1. LDSO 运行 |
| `b2_compare3.sh` | 加分 2. Kimera+ORB-SLAM3+LDSO 对比并分析 |
| `show_all.sh` | 依次运行上面 8 个（约 58 秒） |
| `d1_spy.sh` … `d5_rotation.sh` | 个人 D1–D5（笔答题，备用）：D1 现场读 spy 图并计算；D2–D5 打印要点并打开报告对应页 |
