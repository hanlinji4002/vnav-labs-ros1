# LAB6 要求｜无人机视觉定位（ROS 1 版）

> 记录于 2026-11-13。来源：学校作业平台截图（最高优先级）+ MIT 页面 `https://vnav.mit.edu/labs_2023/lab6/exercises.html` + GitHub 标签 `VNAV2021`。
> 标记：`[学校]` 平台原文；`[MIT]` MIT 页面；`[推断]` 根据资料推断。

## 0. 一句话

两道书面题（Nister 五点法、已知旋转时的最小解），加上用 OpenGV 在一个仿真 rosbag 上逐帧估计相机相对位姿：2D-2D 的 5 点、8 点、2 点法和 3D-3D 的 Arun 3 点法，都带 RANSAC，算相对位姿误差（RPE）并画图比较。截止 **2026-12-30 12:16**。

## 1. 学校要求（最高优先级）

| # | 平台原文 | 意思 |
|---|---|---|
| S1 | 标题「LAB6」 | = MIT Lab 6 |
| S2 | 「26/12/30 12:16截止」 | 2026-12-30 12:16 截止 |
| S3 | 「个人作业」 | 一个人做完全部（MIT 的 Team 部分也自己做） |
| S4 | 「100分」 | 满分 100 |
| S5 | 「LAB6: 无人机视觉定位」 | 中文名称 |
| S6 | 「实验要求：…/labs_2023/lab6/exercises.html」 | 任务内容以 MIT 2023（ROS 1）页面为准 |
| S7 | 「1. 个人部分 i. Nister's 5-point算法 10分 ii. Minimal Solver 10分，其中计算5分，RANSAC 5分」 | D1 10 分；D2 10 分（求解 5 + RANSAC 5） |
| S8 | 「2. 团队实验80分（需检查）i. Initial Setup 10分 ii. 2D-2D求解位姿 40分 iii. 3D-3D求解位姿 30分」 | D3 10、D4 40、D5 30，要现场给助教检查 |
| S9 | 「新lab6的实验数据集：drive.google.com/file/d/1TohOnfjR_FKf_y9wYTEkmv-XCuFPFRPt」 | 用这个新数据集（ROS 2 bag），不用 MIT 页面上的旧 `office.bag` |
| S10 | 「可以把新数据集转换成适配ROS1的，用rosbags即可：python3 -m pip install rosbags==0.11.9；rosbags-convert --src ./vnav-lab6-office --dst office_ros1.bag」 | 用 rosbags 0.11.9 转成 ROS 1 bag |

平台没写报告要求，`[推断]` 和 LAB1–5 一样：可用 ICRA 模板，要能清晰看懂实验结果。

## 2. 本次的额外约定

1. 所有新建的文件都放在虚拟机桌面 `~/Desktop/LAB6/`。
2. 用 **ROS 1（Noetic）+ MIT 仓库 `VNAV2021`**。

## 3. 要交什么（默认做法）

| # | 交付物 | 依据 |
|---|---|---|
| 1 | 实验报告 PDF，含 D1–D5 的推导、图、表和讨论 | `[学校]` 的落地 `[推断]` |
| 2 | 补全的 `lab6` 代码 | `[MIT]` Team |
| 3 | 现场检查 D3–D5 | `[学校]`「需检查」 |

## 4. 任务清单（来自 MIT 页面）

| # | 内容 | MIT 分值 | 学校分值 |
|---|---|---|---|
| D1 | 读 Nister 论文：五点法的主要计算步骤；有哪些退化情况；放进 RANSAC 时找到无外点样本的期望迭代次数 | 20 | 10 |
| D2 | 已知 IMU 给出的相对旋转，设计求剩余自由度（平移方向）的最小解；选做：用它写 RANSAC 伪代码（+5） | 15（+5） | 10（计算 5 + RANSAC 5） |
| D3 | Initial Setup：用 `calibrateKeypoints` 去畸变、转成方向向量，再交给 RANSAC | 5 | 10 |
| D4 | `cameraCallback` 里用 OpenGV 实现 5 点（Nister）、8 点（Longuet-Higgins）、2 点（旋转取真值）+ RANSAC；`evaluateRPE` 算平移误差（单位向量之差）和旋转误差（弦距离）；发布估计位姿到 RViz；交两张图（旋转、平移误差随时间，各 3 条线）；选做：5 点不带 RANSAC（+5） | 45（+5） | 40 |
| D5 | 用深度把匹配点变成 3D 点，Arun 3 点法 + RANSAC，同样算 RPE 并画图 | 20 | 30 |
| 选做 | 用 LAB4 竞速飞行自己录 bag（双目、深度、里程计），把所有方法再测一遍 | +10 | — |

MIT 给的预期：5 点和 8 点大多数帧旋转误差 < 1°、平移误差 < 0.5（5 点略好于 8 点）；2 点大多数帧平移误差 < 0.1；Arun 大多数帧旋转误差 < 0.1°、平移误差 < 0.1。

## 5. 技术要点

| 话题 | 内容 |
|---|---|
| `/tesse/odom` | 机体真值位姿，200 Hz |
| `/tesse/left_cam/rgb/image_raw` | 左前相机 RGB，720 × 480，rgb8 |
| `/tesse/depth_cam/mono/image_raw` | 与 RGB 配准的深度，32FC1，单位米（z 坐标） |

- 数据集 zip 8.6 GB，里面是一个 20.4 GB 的 ROS 2 sqlite bag（全部传感器）；只转 lab6 用到的 6 个话题，ROS 1 bag 约 8.8 GB。3890 帧，237 s。
- rosbags 0.11.9 需要 Python ≥ 3.10，Ubuntu 20.04 自带 3.8，所以在 Mac 上转换。
- Google Drive 下载人多时会返回 "Quota exceeded"，可以先「制作副本」到自己的云端硬盘再下载。
- 相机内参写死在代码里（f = 415.69，主点 (360, 240)，无畸变），与 bag 里的 `camera_info` 一致。
- OpenGV 用 `wstool` 从 `ethz-asl/opengv` 拉取，依赖 `catkin_simple` 和 `eigen_catkin`。

## 6. 这台虚拟机的情况和路线

和 LAB3–LAB5 同一台虚拟机（UTM「Ubuntu20」，Ubuntu 20.04.6 arm64，4 核）。

```
~/Desktop/LAB6/
├── env.sh                 source 它：ROS + 工作区，ROS 日志也写到桌面
├── vnav_ws/               catkin 工作区：lab_6、lab_5、opengv、dependencies
├── downloads/             office_ros1.bag
├── scripts/               批量运行、画图
├── demo/                  给助教检查用的一条命令一个 Deliverable
├── deliverable12answer/   D1、D2
└── results/               日志、图、统计表
```

## 7. 未确认的问题（默认做法写在后面）

1. D1、D2 书面题的排版要求？→ 默认写进报告（LaTeX）。
2. 选做的竞速 bag 算不算分？→ 默认不做。
3. 报告格式是否和 LAB1–5 一样？→ 默认 ICRA 模板。
