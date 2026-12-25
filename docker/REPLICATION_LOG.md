---
venue: IROS
year: 2024
repo: YWL0720__I2EKF-LO
url: https://github.com/YWL0720/I2EKF-LO
commit: 8d2158c
paper: "I2EKF-LO: A Dual-Iteration Extended Kalman Filter Based LiDAR Odometry"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/fetch_data.py, docker/run_demo.sh, docker/headless.launch, docker/record_odometry.py, docker/count_scans.py, docker/evaluate.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: the authors' HIT-TIB bags corridor, parking and hall (3.6 GB, Google Drive) and NTU VIRAL eee_01, eee_03, rtp_03 (zip files of 2.0 to 4.5 GB), all complete, with the public ground truth"
demo: "default: corridor (Table II, 3 minutes); the results below: 6 of the 13 sequences of Tables I and II, complete, scored with the paper's metrics"
run_command: docker build -t i2ekf-lo:demo . && python3 docker/fetch_data.py <data> && docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out i2ekf-lo:demo
result: partial
result_detail: "HIT-TIB end-to-end (paper): corridor 0.088 m (0.058), parking 0.046 (0.054), hall 0.017 (0.050), all under the 0.1 m limit; NTU VIRAL eee_01, eee_03, rtp_03 diverge with the adaptive-noise values of mid360.yaml, so the criterion FAILED; with the default a, b of the code ATE 0.483 (0.294), 0.230 (0.231), 0.592 m (0.360), with the files as released 0.339, 0.825, 0.877; 6 of 13 sequences"
fixes: "ROS apt source replaced (snapshots.ros.org answers 403); Livox-SDK 2.3.0 and livox_ros_driver 2.6.0 added; livox messages built first; headless launch file; topic of NTU VIRAL set; adaptive noise switched on as in the paper (off in the released files)"
image_size: 4.53 GB
build_minutes: 6
work_minutes: 160
date: "2026-12-24"
---

## Summary

I2EKF-LO is a LiDAR-only odometry for ROS 1. It is an iterated Kalman filter that also repeats the correction of the motion distortion with each better state, and that adapts its process noise.

It builds on Noetic without changes to the code. I ran it on six complete sequences of the paper.

- **HIT-TIB (Table II): agrees.** On the authors' three bags the end-to-end error is below 0.1 m, the threshold printed in the table: 0.088, 0.046 and 0.017 m (paper 0.058, 0.054 and 0.050).
- **NTU VIRAL (Table I): not reproduced as a set.** The parameters used for this dataset are not in the repository. With the adaptive-noise values of the only config file that has them (`mid360.yaml`) the filter diverges on all three sequences. Two other settings each agree with the paper on one sequence, a different one each time. Later tests show that the error of a single run there can change a lot when the first scans are left out (see the follow-up tests).

The criterion fixed before the first run asks for all six sequences, so it failed, and the result is `partial`.

## Repository

- One node, `i2ekf_lo_mapping`, derived from FAST-LIO2 and LI-Init, with one config and one launch file per LiDAR. There is no evaluation script. There is one branch; the code is of May 2024.
- **Dual iteration:** `mapping/max_undistort` is the maximum number of undistortions per frame. The value 1 gives the plain iterated filter, "w/o i2" in the paper.
- **Adaptive process noise (Eq. 19):** `adaptive_cov/use`. It is off by default in the code. Only `config/mid360.yaml` lists it, with `use: false`, `K: 100`, `a: 50`, `b: 10`. The code's defaults are `K` 1, `a` 1.5, `b` 5 (`laserMapping.cpp:980-982`). The paper gives `K` = 100 and the constant 0.01, but no values for `a` and `b` (α and γ there): they are "based on the movement scale".
- **Motion model:** the node predicts with a velocity in the body frame (`IMU_Processing.hpp:240`) and interpolates in SE(3) (`laserMapping.cpp`, `iterCurrentPoint3D`). I take this as motion model 2 of the paper and compare with the row "M 2". Model 1 is not in the released code, so that row was not run.
- **Issues:** in #3 the author says that `dance.bag` needs `initialization/cut_frame: true` with `mid360.yaml`. #7 and #9 ask for the parameters for M2DGR, UrbanLoco and NTU VIRAL and have no answer.
- Pull request #10 (open) initialises `time_last_scan`, which the second frame reads before it is set. It is not applied in the image; the follow-up tests try it.

## Steps

1. **Data.**

   | dataset | paper | used here |
   |---|---|---|
   | HIT-TIB, Google Drive folder of the README | hall, parking, corridor (Table II) | all three |
   | NTU VIRAL, Hugging Face copy of its authors | eee_01-03, rtp_01-03 (Table I) | eee_01, eee_03, rtp_03 |
   | M2DGR room_01-03 | Table I, Table III | no: OneDrive links that need a guest session |
   | UrbanLoco | Table I, Table III | no: the paper does not name the sequence, and the download limit of 10 GB was used up |

   eee_01 was already here as a ROS 2 copy and was converted back; its scans are the same bytes. For the runs after the first one, eee_03 and rtp_03 were reduced to the LiDAR topic, copied unchanged. Two LiDARs are on the drone; I used the horizontal one.
2. **Criterion, written before the build and the first run.** Settings: the full method of the paper, so adaptive noise on with the values of `mid360.yaml` (I took them for the only ones and overlooked the defaults in the code); HIT-TIB with `cut_frame: true` as in issue #3; NTU VIRAL with `ouster.yaml`. Limits: ATE at most 1.25 times row "M 2" of Table I (evo, rigid alignment, whole sequence), end-to-end error below 0.1 m, and no scan lost.
3. **Build.** `snapshots.ros.org` answers 403, so the image uses `packages.ros.org`. Livox-SDK and `livox_ros_driver` are added. The bags contain messages of `livox_ros_driver2`; they have the same definition (same MD5 sum), and the node accepts them.
4. **First run, at real time: criterion failed.** HIT-TIB passed. All three NTU VIRAL sequences diverged, eee_01 and eee_03 when the drone takes off.
   My first formula for the expected number of poses was wrong (19 scans that are not split instead of `cut_frame_init_num`); I corrected it after the first sequence. The number of poses did not change.
5. **Files as released.** Only the topic of NTU VIRAL set, adaptive noise off. No divergence; eee_01 is within the limit.
6. **Search on eee_03 only.** Seven settings, table below. The one that agrees best has the `K` of Eq. 19 and the code's defaults for `a` and `b`.
7. **Check on the other two sequences**, with limits written before the run: failed (0.483 and 0.592 m). As decided before, I tried no more settings. `MODE=paper` uses this setting for NTU VIRAL, because the first one diverges.
8. **Ablation and repetition.** One undistortion per frame on all six sequences, then all six again with the final image. These runs, the released files and the search were played at 2x. The node queues all scans, and every run has the exact number of poses.
9. **Evaluator check.** `evo_ape tum -a` gives the same value as `docker/evaluate.py` (eee_01, released files: 0.339 m).

## Result

**First run, the one of the criterion** (corridor scored with the corrected number of poses):

```
[demo] paper corridor 1676 scans, 10030 of 10030 poses, path 142.2 m, end to end 0.088 m (Table II: 0.058, limit 0.1): ok
[demo] paper parking  3976 scans, 23830 of 23830 poses, path 332.3 m, end to end 0.046 m (Table II: 0.054, limit 0.1): ok
[demo] paper hall     3659 scans, 21928 of 21928 poses, path 223.0 m, end to end 0.017 m (Table II: 0.050, limit 0.1): ok
[demo] paper eee_01   3987 scans, 11920 of 11920 poses, path 195959.2 m, ATE RMSE 14516.339 m (Table I: 0.294, limit 0.367, 4318 pairs), at the prism 14516.267 m: NOT ok
[demo] paper eee_03   1814 scans, 5401 of 5401 poses, path 53598.8 m, ATE RMSE 4729.185 m (Table I: 0.231, limit 0.289, 1535 pairs), at the prism 4729.096 m: NOT ok
[demo] paper rtp_03   3557 scans, 10630 of 10630 poses, path 308761.1 m, ATE RMSE 29098.390 m (Table I: 0.360, limit 0.450, 3166 pairs), at the prism 29098.413 m: NOT ok
[demo] RESULT: FAIL
```

**HIT-TIB, end-to-end error (m), Table II**

| | paper | ours | ours again | paper w/o i2 | ours w/o i2 | ours, files as released |
|---|---|---|---|---|---|---|
| corridor | 0.058 | 0.088 | 0.088 | 0.075 | 0.086 | 0.078 |
| parking | 0.054 | 0.046 | 0.041 | 0.074 | 0.047 | 0.058 |
| hall | 0.050 | 0.017 | 0.011 | 0.053 | 0.014 | 0.671 |

The dual iteration makes no visible difference here: at most 0.003 m, in both directions, while two equal runs differ by up to 0.006 m. The paper reports a gain of 0.003 to 0.020 m.

**NTU VIRAL, ATE RMSE (m), Table I**

| | paper M 2 | a=50, b=10 (criterion) | files as released | a=1.5, b=5 | again | paper w/o i2 | ours w/o i2 (a=1.5, b=5) |
|---|---|---|---|---|---|---|---|
| eee_01 | 0.294 | diverged | **0.339** | 0.483 | 0.483 | 0.232 | 0.216 |
| eee_03 | 0.231 | diverged | 0.825 | **0.230** | 0.230 | 0.237 | 2.862 |
| rtp_03 | 0.360 | diverged | 0.877 | 0.592 | 0.591 | 0.831 | 0.671 |

- Bold: within the limit (0.368, 0.289 and 0.450 m). No setting meets it on all three sequences.
- **Ablation.** As in the paper, the dual iteration is worse on eee_01 and better on rtp_03. The sizes differ: on eee_03 the plain filter has 2.862 m here and 0.237 m in the paper. With even time stamps it has 0.245 m (follow-up tests), and these single runs cannot rank the two variants.
- **Lever arm.** The ground truth is the position of a prism 0.41 m from the LiDAR, which the paper does not mention. This distance alone costs about 0.2 m. With it compensated, the runs with a=1.5, b=5 have 0.445 (eee_01), 0.125 (eee_03) and 0.488 m (rtp_03).

**Search on eee_03** (paper 0.231 m, limit 0.289 m)

| change to `ouster.yaml` | ATE (m) |
|---|---|
| none (as released) | 0.825 |
| `point_filter_num: 1` | 1.209 |
| `cut_frame: false` | 0.416 |
| both | 0.746 |
| `point_filter_num: 1`, adaptive with a=50, b=10 | diverged |
| adaptive with a=1.5, b=5 | **0.230** |
| `point_filter_num: 1`, adaptive with a=1.5, b=5 | 32.1 |
| `point_filter_num: 1`, `gyr_cov` and `acc_cov` 1.0 | 0.238 |

### Why does NTU VIRAL differ?

Not known in full. The values of `a` and `b` used for the paper are not published, and the result of one run is not stable: see the next section.

## Follow-up tests (2026-12-24, after the result)

A diagnosis, with the runs and the limits written down before. It does not change the criterion, its FAIL or the result. Played at 3x, every pose present, ATE RMSE in m. K is 100.

| NTU VIRAL | eee_01 | eee_03 | rtp_03 |
|---|---|---|---|
| paper, M 2 (limit) | 0.294 (0.368) | 0.231 (0.289) | 0.360 (0.450) |
| **a=50, b=10**: as recorded | diverged | diverged | diverged |
| even time stamps | 296 and 5057 (two runs) | **0.210** | already even |
| `time_last_scan` set (#10) | diverged | diverged | diverged |
| **a=1.5, b=5**: as recorded | 0.483 | **0.230** | 0.592 |
| even time stamps | 2.826 | **0.226** | already even (0.591) |
| `time_last_scan` set (#10) | **0.207** | 0.407 | **0.266** |
| first scan left out | **0.214** | **0.238** | 9.575 |
| first 2 scans left out | **0.220** | **0.229** | 3.011 |
| first 3 scans left out | 0.393 | **0.230** | **0.241** |
| **a=5, b=10**: as recorded | **0.247** | 0.820 | 0.844 |
| **files as released**: as recorded | **0.339** | 0.825 | 0.877 |
| even time stamps | **0.289** | 1.010 | already even |
| `time_last_scan` set (#10) | **0.247** | 0.809 | 0.802 |

Bold: within the limit. No row is within it on all three sequences.

- **Sensitivity.** With a=1.5, b=5, the complete bag and the bag without its first one, two or three scans, long before take-off, give 0.21 to 0.48 m on eee_01 and 0.24 to 9.6 m on rtp_03. On eee_03 they give 0.23 to 0.24 m, but the small change of #10 gives 0.41 m there. So one run cannot show which setting or which variant is better, and the differences in the tables above are partly chance.
- **Time stamps.** eee_01 and eee_03 have 69 to 113 ms between scans, but the points of every scan cover 100 ms, so an even spacing fits the point times. rtp_03 is already even. The script of the dataset authors puts the stamps on an even grid; I used the same rule. It stops the divergence with a=50, b=10 on eee_03, but not on eee_01.
- **`time_last_scan` (#10).** The read before the value is set is real (`IMU_Processing.hpp`, `Forward_propagation_without_imu`: only the `else` branch sets it). The change moves the first poses by millimetres, and the final error as much as leaving out a scan does. It does not stop the divergence. On corridor: 0.094 m (0.088 without it).
- **Eq. 19.** The code and the paper agree: `a` is the steepness, `b` the offset, and the noise is half of `K` when the correction of the velocity is `b/a`: 0.2 (m/s or rad/s) for 50 and 10, 3.3 for 1.5 and 5. With `a` and `b` swapped the noise stays at 0.01, close to the released files (0.850 m on eee_03). I found no reading in which 50 and 10 work on all three sequences. They are in the file for the Livox on a ground robot, and the paper says that the values depend on the movement scale, so the code does not contradict the paper. The initial values of the variables in `laserMapping.cpp:102-104` are a third set (100, 5, 10); `nh.param` always replaces them.
- **Ablation on eee_03** (a=1.5, b=5, one undistortion): 2.862 m as recorded, 0.245 m with even time stamps (paper 0.237), 0.729 m with #10. The large value does not remain.
- **Two lines without effect.** `SKEW_SYM_MATRX(v)` (`so3_math.h:8`) is a list of nine numbers for `<<`. In `IMU_Processing.hpp:250-251` it stands inside a product, so C++ takes only the first number, 0.0, and both blocks of `F_x` are set to zero. A test program confirms it. `skew_sym_mat(v)` of the same header gives the matrix; the first line then equals a numerical derivative, the second one needs `dt * dt`. `Reforward_propagation_without_imu`, which is used with the adaptive noise, does not have the two blocks. With the blocks corrected in both functions the results are not better: a=50, b=10 still diverges, a=1.5, b=5 gives 0.514, 1.694 and 354 m, the released files 0.259, 0.847 and 0.742 m; corridor gets worse (0.634 m), parking (0.045 m) and hall (0.013 m) stay. So this is an observation, not a proposed fix.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/YWL0720__I2EKF-LO.git
cd YWL0720__I2EKF-LO
docker build -t i2ekf-lo:demo .
python3 docker/fetch_data.py <data>          # corridor, 0.7 GB
mkdir -p <out>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out i2ekf-lo:demo
```

The other sequences of this log (13.8 GB to download, and more on disk: the bag of rtp_03 alone has 14 GB; about 35 minutes at real time):

```
python3 docker/fetch_data.py <data> parking hall eee_01 eee_03 rtp_03
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out \
  -e SEQUENCES="corridor parking hall eee_01 eee_03 rtp_03" i2ekf-lo:demo
```

Add `-e MODE=released` for the files as released and `-e MODE=wo_i2` for the ablation. The first run of NTU VIRAL is `-e EXTRA="adaptive_cov: {use: true, K: 100.0, a: 50.0, b: 10.0}"`.

## Limitations / notes

- 6 of the 13 sequences of Tables I and II. M2DGR, UrbanLoco, the other three sequences of NTU VIRAL, the baselines, Table III (time) and Fig. 6 (normal, dance) were not run.
- The end-to-end error compares the first and the last pose, as in the paper. It says nothing about the error in between.
- The containers ran with 2 CPUs on a shared computer with a load of 5 to 34 on 16 threads. No timing is reported.
- `CMakeLists.txt` fixes the number of OpenMP threads from the CPU count at build time (3 here).

## Reviewer note (2026-12-24)

All 34 saved trajectories were scored again with a separate script (own alignment, estimate interpolated at the ground-truth times, so about twice as many pairs). The end-to-end errors are identical.
The ATE of the NTU VIRAL runs changes by up to 0.08 m below 1 m (a=1.5, b=5: 0.510 / 0.229 / 0.562 m; files as released: 0.362 / 0.748 / 0.863 m) and no verdict changes.
The defaults a = 1.5 and b = 5 were checked in `laserMapping.cpp:981-982`. The criterion is older than the build. The result stays **partial**: the criterion failed on NTU VIRAL, whose settings are not published.
