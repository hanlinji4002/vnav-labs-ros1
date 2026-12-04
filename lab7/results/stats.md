# LAB7 results: errors with respect to the ground truth on MH_01_easy

Translation part, in metres, computed with evo from the trajectories in `traj/`
(ground truth: `state_groundtruth_estimate0/data.csv` of the sequence, converted with `evo_traj euroc ... --save_as_tum`).

## Absolute pose error (APE)

| System | Alignment | RMSE | mean | median | std | min | max |
|---|---|---|---|---|---|---|---|
| Kimera-VIO | none | 0.371 | 0.336 | 0.388 | 0.158 | 0.010 | 0.664 |
| Kimera-VIO | SE(3) | 0.192 | 0.171 | 0.145 | 0.089 | 0.042 | 0.400 |
| Kimera-VIO | Sim(3) | 0.180 | 0.155 | 0.131 | 0.091 | 0.021 | 0.440 |
| ORB-SLAM3 | none | 6.279 | 5.982 | 5.187 | 1.908 | 2.616 | 11.142 |
| ORB-SLAM3 | SE(3) | 0.042 | 0.038 | 0.045 | 0.017 | 0.001 | 0.091 |
| ORB-SLAM3 | Sim(3) | 0.023 | 0.021 | 0.017 | 0.011 | 0.002 | 0.059 |
| LDSO | SE(3) | 1.520 | 1.422 | 1.626 | 0.537 | 0.317 | 2.514 |
| LDSO | Sim(3), scale x1.498 | 0.043 | 0.038 | 0.034 | 0.021 | 0.003 | 0.085 |

## Relative pose error (RPE) over 1 m of travelled distance (all pairs, SE(3) aligned)

| System | RMSE | mean | median | max |
|---|---|---|---|---|
| Kimera-VIO | 0.031 | 0.026 | 0.021 | 0.121 |
| ORB-SLAM3 | 0.020 | 0.017 | 0.015 | 0.055 |

## Trajectories

| | Kimera-VIO | ORB-SLAM3 | LDSO | ground truth |
|---|---|---|---|---|
| Poses written | 811 (keyframes, 5 Hz) | 3678 (every tracked frame, 20 Hz) | 707 (keyframes) | 36382 (200 Hz) |
| Poses associated with the ground truth | 805 | 3638 | 692 | - |
| Path length (m) | 79.22 | 81.48 | 53.06 (own scale), 79.49 after Sim(3) | 80.63 |
| Alignment to the ground truth | 1.0 deg, 0.32 m | 110.6 deg, 5.05 m | 124.1 deg, 5.06 m, scale 1.498 | - |
| Run time for the sequence | 31.7 s | real time (about 184 s) | 373 s | 181.9 s |

LDSO without the final pose-graph optimization (`traj/ldso_noloop.txt`): APE RMSE 0.055 m after Sim(3) alignment.
Kimera is not deterministic (parallel modules, faster than real time): an earlier run with the same settings gave 0.252 m APE RMSE (SE(3)).
