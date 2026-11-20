# VNAV Labs (ROS 1)

Labs of MIT 16.485 *Visual Navigation for Autonomous Vehicles*, done with ROS 1 Noetic on Ubuntu 20.04 and the MIT starter code (tag `VNAV2021`).

## LAB3: 3D Trajectory Following

Geometric tracking controller on SE(3) (Lee et al., 2010) for a simulated quadrotor that follows a circle of radius 5 m at 2.5 m/s in the TESSE simulator. Left: RViz; right: simulator window (preview at 4× speed, click for the full video).

[![LAB3 flight: RViz and the TESSE simulator](lab3/results/lab3_flight.gif)](lab3/results/lab3_rviz_sim_side_by_side.mp4)

Full video (40 s): [`lab3/results/lab3_rviz_sim_side_by_side.mp4`](lab3/results/lab3_rviz_sim_side_by_side.mp4)

With the final gains (k<sub>x</sub> = 10, k<sub>v</sub> = 5, k<sub>R</sub> = 30, k<sub>ω</sub> = 2.5) the drone settles on the circle 1.8 s after take-off and then tracks it with an 8.6 mm position error and a 2.35° heading lag; a hover step overshoots by 1 %.

| Folder | Content |
|---|---|
| [`lab3/lab3要求.md`](lab3/lab3要求.md) | Requirements of the lab |
| [`lab3/code`](lab3/code) | Code for an Apple-silicon Mac (Ubuntu 20.04 arm64 virtual machine, simulator through box64) |
| [`lab3/codeforWindows`](lab3/codeforWindows) | Code for Windows (WSL2 Ubuntu 20.04, x86-64) |
| [`lab3/deliverable12answer`](lab3/deliverable12answer) | Answers to Deliverables 1 and 2 |
| [`lab3/results`](lab3/results) | Flight video |

## LAB4: UAV Control and Racing

Minimum-snap trajectories through the 12 gates of a race course (`mav_trajectory_generation`), flown by the LAB3 controller in the TESSE simulator. Videos: RViz on the left, simulator window on the right, real time.

- Stable final run, 40.9 s: [`lab4/results/lab4_stable_rviz_sim.mp4`](lab4/results/lab4_stable_rviz_sim.mp4). With v<sub>max</sub> = 10 m/s, a<sub>max</sub> = 12 m/s<sup>2</sup> and the desired state published at 100 Hz, the drone passes every gate within 1.7 cm of its centre. One via point between gates 9 and 10 keeps it 3.0 m from the wall in that turn.
- Racing run (optional extra credit), 10.2 s: [`lab4/results/lab4_racing_rviz_sim.mp4`](lab4/results/lab4_racing_rviz_sim.mp4). Segment times are chosen under acceleration limits, with a 5 m run-out after the last gate. The drone passes all 12 gates and reaches 15 m/s (MIT record: 10.3 s).
- Later optimization round on this branch: pre-hover release, 20 ms horizontal attitude preview and a closed-loop surrogate search over gate offsets and segment times bring the official-physics run to 3.195 s. A 14 rad/s physics variant (four bytes in `globalgamemanagers`, restored after every run) reaches 2.483 s; it is **not comparable** with official-physics results. Code and evidence: [`lab4/codeforRacing2p483`](lab4/codeforRacing2p483).

| Folder | Content |
|---|---|
| [`lab4/lab4要求.md`](lab4/lab4要求.md) | Requirements of the lab |
| [`lab4/code`](lab4/code) | Code (Part 0, Parts 1.1-1.3, the via-point copy used for the final run, scripts) for an Apple-silicon Mac (Ubuntu 20.04 arm64 virtual machine, simulator through box64) |
| [`lab4/codeforRacing`](lab4/codeforRacing) | Racing version: time allocation under acceleration limits and run-out after the last gate |
| [`lab4/deliverable12answer`](lab4/deliverable12answer) | Answers to Deliverables 1 and 2 |
| [`lab4/results`](lab4/results) | Flight videos |
| [`lab4/codeforRacing2p483`](lab4/codeforRacing2p483) | 2.483 s racing round: pre-hover release, attitude preview, surrogate search, timer/HUD and run evidence (14 rad/s physics variant, disclosed) |

## LAB5: Feature Tracking

Keypoint detection, description and matching with SIFT, SURF, ORB and FAST+BRIEF, and Harris corners tracked with Lucas-Kanade, on a pair of images and on two rosbags (a real 30 fps camera and the TESSE simulator); dense Farneback optical flow as the optional part. Green: inliers after RANSAC, red: outliers.

![SIFT matches between box.png and box_in_scene.png](lab5/results/figures/box_SIFT_inliers_outliers.png)

- Pair of images: SIFT keeps 82 inliers out of 102 matches that pass the ratio test (80.4 %); the handout example has 78 of 93.
- Video: between consecutive frames every method keeps 85-99 % inliers. On the real bag ORB has the most inliers (687 per frame pair) and LK the highest ratio (99.3 %).

| Folder | Content |
|---|---|
| [`lab5/lab5要求.md`](lab5/lab5要求.md) | Requirements of the lab |
| [`lab5/code`](lab5/code) | Code (the five trackers, optical flow, SIFT/SURF/BRIEF built on the system OpenCV 4.2, scripts) for an Apple-silicon Mac (Ubuntu 20.04 arm64 virtual machine) |
| [`lab5/deliverable12answer`](lab5/deliverable12answer) | Answers to Deliverables 1 and 2 |
| [`lab5/results`](lab5/results) | Figures, statistics tables and answers to Deliverables 3-8 |

## LAB6: UAV Visual Localization

Frame-to-frame relative pose of the drone camera with OpenGV on the office sequence of the TESSE simulator (3890 RGB and depth images, 237 s): 2D-2D with Nistér's 5-point, the 8-point and the 2-point method (rotation known), 3D-3D with Arun's method on the depth images, each inside RANSAC, evaluated by the relative pose error (RPE) against the ground truth. Median RPE of every method:

![Median rotation and translation RPE of all methods](lab6/results/figures/fig_summary.png)

- With RANSAC and re-estimation on the inliers: 5-point 0.36° and 0.29, 8-point 0.23° and 0.21 (rotation, translation between unit vectors); 2-point 0.071; Arun 0.058° and 1.2 cm, with the metric scale from the depth.
- Without RANSAC (optional) the outliers ruin the estimates, e.g. 19.3° for the 5-point method.

| Folder | Content |
|---|---|
| [`lab6/lab6要求.md`](lab6/lab6要求.md) | Requirements of the lab |
| [`lab6/code`](lab6/code) | Code (the four estimators with and without RANSAC, RPE, OpenGV patch, data conversion, demo scripts) for an Apple-silicon Mac (Ubuntu 20.04 arm64 virtual machine) |
| [`lab6/deliverable12answer`](lab6/deliverable12answer) | Answers to Deliverables 1 and 2 |
| [`lab6/results`](lab6/results) | Figures, screenshots, statistics table and answers to Deliverables 3-5 |
