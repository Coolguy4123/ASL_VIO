# Cal Poly Pomona Autonomous System Lab - MARVIN VIO
Freeman Y

We estimate where the MARVIN vehicle drove from its camera and IMU only (visual-inertial odometry, VIO), using OpenVINS. One recording: `episode_2`.

# Notes
- Everything is based on episode 2
- OpenVINS (ROS 2 Humble) is installed in `vio/ws`.
- Logs and images are turned into ROS bags by `vio/scripts/make_bag.py`.
- How to run: [vio/README.MD](vio/README.MD).

## Start here (new collaborators)
1. Read this file, then [vio/README.MD](vio/README.MD) (how to run) and [vio/scripts/README.md](vio/scripts/README.md) (what each script does).
2. The raw recording `episode_2/` is not in git. The two derived files the scripts need are in `csv/`: copy them into `episode_2/` (`cp csv/*.csv episode_2/`) or remake them with `DataPreprocess.ipynb`.
3. Bags, results and the OpenVINS build (`vio/bags`, `vio/results`, `vio/ws`) are not in git either: remake them with the commands in `vio/README.MD`.

## Limitations
- One recording, one route.
- 232 s data hole (591 to 823 s): only the first 590 s are usable.
- Camera calibration is for 1280x720 but the frames are 640x480: the camera numbers are a guess.
- Camera mounting (rotation and position) and extrinsics a guess.
- Image timestamps are 0.425 s late. Fixed in the bags, **not** in `unified.csv`.
- Ground truth is ordinary GPS (2 to 3 m); the first 31 s have no usable fix.
- The path is still 1.3x (standstill start) to 2x (whole drive) too long.
- ** The vehicle vibrates a lot** ; the IMU is only 100 Hz and the camera only 5 to 10 Hz.
- `default` settings fail when the vehicle already moves at the start; `moving_start` is stable but less accurate.
- Runs of the same setting differ by about ±1 m.

# Folders
| Folder | What it is |
|---|---|
| `DataPreprocess.ipynb` | Analysis of the recording (steps below) |
| `IMU_Vibrations.ipynb` | Raw IMU, noise and low-pass filter plots |
| `csv/` | `unified.csv` (one row per camera frame) and `imu_raw.csv` (every IMU sample), made by `DataPreprocess.ipynb` |
| `episode_2/` | The raw recording (not in git) |
| `vio/` | Scripts, settings and results for OpenVINS |
| `docs/` | Reference: ROS 2 system design (`image.png`, `ROS 2 Design Docs.pdf`) |

DataPreprocess does the following
1. Get the csv paths
2. Analyze the dataset
3. IMU noise analysis
4. Time synchronization
5. Combine into one unified csv

# Key data
**Recording**

| Item | Value |
|---|---|
| Length | 979 s |
| IMU / GNSS / camera | 100 Hz / 4 Hz / 5 to 10 Hz (5,742 frames, 640x480) |
| Data hole (IMU, GNSS, speed) | 591 to 823 s |
| Usable drive | 30 to 590 s, about 208 m |

**Timing**

| Item | Value |
|---|---|
| Image timestamp offset | **-0.425 s** (images are 0.425 s late), ±0.02 s |
| Speed and yaw rate | 0.15 s behind the IMU |
| Offset left after the fix | 1 to 10 ms |
| How it was found | image motion vs gyro yaw rate, correlation 0.996 |

**IMU, parked**

| Item | Value |
|---|---|
| Gyro bias x y z | -0.0003, 0.0013, -0.0001 rad/s |
| Noise (std) | gyro 0.002 rad/s, accel 0.02 to 0.04 m/s² |
| Noise density | gyro 0.0002 rad/s/√Hz, accel 0.002 to 0.003 m/s²/√Hz |
| Accel x and y offsets | 0.2 and 0.3 m/s² (vehicle tilt, not drift) |
| Gravity | 9.794 m/s² |

**IMU, driving**

| Item | Value |
|---|---|
| Vibration (std) | accel 1.0 m/s², gyro 0.044 rad/s |
| Compared with parked | gyro 18 to 22 times, accel 33 to 38 times |
| Vibration frequency | 8 to 50 Hz (peaks near 10, 20, 32 to 38 Hz) |
| Real motion | below about 3 Hz |
| Real acceleration above 0.1 m/s² | only 6% of the drive |

**Camera (estimate)**

| Item | Value |
|---|---|
| fx, fy | 656 px |
| cx, cy | 337, 254 px |
| Made from | the 1280x720 calibration, cropped to 4:3, scaled by 2/3 |

# Results and Key Data
Error = RMS distance to GNSS (path rotated and shifted, not scaled).

| Run | Settings | True path | OpenVINS path | Error | With one scale number |
|---|---|---|---|---|---|
| `seg_c_auto` (427 to 590 s, parked start) | `default` | 44 m | 57 m (1.28x) | 2.5 m | 1.2 m |
| `seg_a_full_moving_start` (whole drive) | `moving_start` | 208 m | 418 m (2.0x) | 55.6 m | 5.2 m |

Other results
- `default` when the vehicle already moves: runaway, 26,039 m instead of 99 m.
- IMU noise too low: path 4.5x too long. Too high: 12x.
- IMU low-passed at 5 Hz: worse (5.4x on the whole drive).
- Scale fixed afterwards with the logged speed (an older script, now removed): 177 m, 1.5 m error (not pure VIO).
- EKF with OpenVINS + wheel speed + gyro (`vio/scripts/fuse_ekf.py`, not pure VIO): whole drive 189 m, **1.7 m** error (55.6 m without); `seg_c` 0.6 m (2.5 m without). Same as wheel speed + gyro alone, but with the wheel speed missing OpenVINS keeps the error low (1.9 m against 6.4 m).

Why the path is too long: wrong IMU noise setting, a bad start while moving, steady speed (little acceleration to measure scale), and little depth in the images.

# Future Work for Improvements
**Next recording**
- Start every run with a long standstill (30 s or more).
- Add stops and starts, S-turns and speed changes, so OpenVINS can learn the scale.
- Fix the camera timestamp: stamp at capture, small buffer.
- Set the camera resolution on purpose and calibrate at that same resolution.
- IMU at 200 Hz or more; mount it with vibration damping.
- Watch the logging so there are no data holes.
- Better ground truth: RTK GPS or surveyed markers.

**Calibration**
- Calibrate the camera at 640x480 (checkerboard).
- Calibrate camera-IMU mounting and time offset (Kalibr) instead of guessing.

**Method**
- Add a second camera (stereo): scale becomes directly measurable.
- Fuse wheel speed with the VIO path to fix the scale. Done with an EKF (`fuse_ekf.py`); a live ROS node is still open.
- Restart at every long stop and chain the pieces.
- Retest the IMU filter with a matching start-up threshold and another cutoff.
- Tune `moving_start`: start-up thresholds, noise 0.05, online calibration off.
- Compare with another VIO (VINS-Fusion, ORB-SLAM3 mono-inertial).

**Evaluation**
- Several runs per setting; report mean and spread.
- Use a standard error measure (ATE with `ov_eval`).
- Test the open guesses: do stops teach the scale, does a long stop start better than a short one?

**Software**
- Apply the 0.425 s correction in `unified.csv` (needed before any imitation-learning data).
