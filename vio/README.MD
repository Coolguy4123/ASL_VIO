# How to run

This folder runs **OpenVINS** on our recording `episode_2`: it reads the camera images and the IMU and estimates where the vehicle went. Every run is compared with the GNSS track automatically.

There are two runs and two bags, nothing else:

| Run folder | Bag | Covers | Settings | Why |
|---|---|---|---|---|
| `seg_c_auto` | `seg_c_undist` | 427 to 590 s (parked for 40 s, then drives) | `default` | the most accurate test |
| `seg_a_full_moving_start` | `seg_a_undist` | 30 to 590 s (the whole drive before the data hole, one piece) | `moving_start` | the whole drive |

The two settings differ only in how OpenVINS starts: `default` assumes a standstill start, `moving_start` is for a vehicle that is already moving. The recording begins while moving, so the whole drive needs `moving_start`. Details in `config/openvins/README.md`.

## What is in here

| Folder | What it holds |
|---|---|
| `config/` | `camera/` calibration, `openvins/` the settings folders |
| `scripts/` | make bags, run OpenVINS, compare with GNSS, check, fuse with wheel speed (EKF) |
| `bags/` | `seg_c_undist`, `seg_a_undist` (lens distortion removed, image time moved by -0.425 s) |
| `results/` | the two runs above, plus the GNSS ground truth |
| `ws/` | OpenVINS itself (downloaded and built here) |

Each folder has a small README of its own. The IMU, GNSS and speed have a 232 s hole (591 to 823 s), so nothing after 590 s is used.

## Run it

From the project folder (`ASL_VIO`):

```bash
# 1. make a bag for a time range (needs episode_2/unified.csv and imu_raw.csv from DataPreprocess.ipynb)
#    change --start, --end (seconds) and --out; stay out of the data hole (591 to 823 s)
source /opt/ros/humble/setup.bash
python3 vio/scripts/make_bag.py --start 427 --end 590 --out vio/bags/seg_c_undist \
    --image-time-shift -0.425 --undistort-with vio/config/camera/rgb_intrinsics_640x480.yaml
#    optional: add --imu-lowpass 5 to remove the IMU vibration faster than 5 Hz, and use another --out name

# 2. run OpenVINS (plays in real time)
vio/scripts/run_openvins.sh seg_c_undist                                   # parked start: default settings
CONFIG_DIR=vio/config/openvins/moving_start OUT_NAME=seg_a_full_moving_start \
    vio/scripts/run_openvins.sh seg_a_undist                               # whole drive: moving start
#    OUT_NAME = name of the results folder, LIGHT=1 = small files (no Foxglove bag)

# 3. nothing printed here = nothing still running
pgrep -af "[r]un_subscribe_msckf|[r]os2 (bag|launch|run)|[i]mage_transport/republish"

# 4. optional: standstills (good places to start), and OpenVINS speed vs the logged speed
python3 vio/scripts/find_stops.py
python3 vio/scripts/check_run.py seg_c_auto
```

## What you get

When a run ends, `vio/results/<run>/` contains, automatically:

| File | What it is |
|---|---|
| `vs_gnss.png` | OpenVINS path vs GNSS (left) and the distance between them over time (right) |
| `metrics.txt` | the same as numbers: path lengths, average / RMS / worst error, best scale factor |
| `map.kml` | both paths for Google Earth or Google My Maps: yellow = GNSS, magenta = OpenVINS |
| `foxglove/` | a bag with the OpenVINS path and the GNSS path together, plus the EKF path if `fuse_ekf.py` ran before (not made with `LIGHT=1`) |
| `openvins.log` | OpenVINS's own messages; read this first if something looks wrong |

The OpenVINS path is only rotated and shifted onto GNSS, never stretched, so a wrong scale stays visible.

**Map (KML):** `map.kml` has the GNSS track and the OpenVINS path as two lines on the ground, plus a start marker. To look at it:
- **Google Earth (web):** go to earth.google.com/web, open the menu, choose Projects, then Import KML file from computer, and pick `vio/results/<run>/map.kml`. Switch to the satellite view and zoom to the line.
- **Google My Maps:** go to mymaps.google.com, create a map, click Import, and choose the file.
- **Google Earth Pro** (desktop): File, Open.

The file contains the real coordinates, so it is not committed (`vio/results/` is git-ignored) and you should be careful about sharing it. Only the app you open it in sees the location; the scripts send nothing anywhere. The magenta line is the VIO path after being lined up with GNSS, so a path that is too long shows up as magenta running past the yellow line. GNSS is accurate to only about 2 to 3 m, so look at the shape and the length, not small gaps.

**Foxglove:** open `vio/results/<run>/foxglove/foxglove_0.db3`.

| Panel | Topic |
|---|---|
| Image, plain camera | `/cam0/image_raw/compressed` |
| Image, tracked corners | `/ov_msckf/trackhist/compressed` |
| 3D, display frame `global` | `/ov_msckf/pathimu` (VIO), `/ground_truth/path` (GNSS), `/viwo_ekf/path` (EKF), `/ov_msckf/points_msckf`, `/ov_msckf/points_slam` |

Skip `poseimu` and `odomimu` in the 3D panel: their timestamps don't match `/tf`. **RViz** (live, start it before the run): `rviz2 -d vio/ws/src/open_vins/ov_msckf/launch/display_ros2.rviz`.

## Results

Error = RMS distance between the OpenVINS path and GNSS (rotated and shifted, not scaled).

| Run | True path (GNSS) | OpenVINS path | Error | With one scale number |
|---|---|---|---|---|
| `seg_c_auto` | 44 m | 57 m (1.28x) | 2.5 m (worst 5.5 m) | 1.2 m |
| `seg_a_full_moving_start` | 208 m | 418 m (2.0x) | 55.6 m (worst 126.8 m) | 5.2 m |

- **`seg_c_auto`** works well. Three runs of the same settings gave 54 to 59 m and 2.5 to 4.8 m.
- **`seg_a_full_moving_start`** is stable for all 556 s (height stays within -5.9 and 5.3 m, 3422 of 3432 frames) and has the right shape and turn, but the path is about 2 times too long. It was 3.4 times too fast in the first minute and about 1 time in the last 100 s, probably because the stops and restarts give OpenVINS a little acceleration to learn the scale from (a guess, not tested).
- After fixing the scale with one number, both are off by about 2.5 to 2.7% of the distance, so the shape is about equally good. The big difference is the scale.

**EKF: OpenVINS + wheel speed + gyro** (`python3 vio/scripts/fuse_ekf.py <run>`, **not pure VIO**). An Extended Kalman Filter with the state [position, heading, speed, kappa], where kappa = how many times too fast OpenVINS is. The gyro drives the prediction. The updates are the wheel speed, OpenVINS's heading, and OpenVINS's velocity (which equals kappa times the real speed, so the wheel speed lets the filter learn kappa). GNSS is **not** used by the filter, only for scoring. It looks only at the past, so it could run live.

| Run | OpenVINS as it is | EKF | Wheel speed + gyro only (no OpenVINS) |
|---|---|---|---|
| `seg_c_auto` | 57 m, 2.5 m error | 41 m, **0.6 m** | 41 m, 0.6 m |
| `seg_a_full_moving_start` | 418 m, 55.6 m error | 189 m, **1.7 m** | 189 m, 1.7 m |

- **While the wheel speed is available, OpenVINS adds nothing to the position:** the EKF equals wheel speed plus gyro. The gyro already gives the heading.
- **OpenVINS helps when the wheel speed is missing.** `--drop-wheel START END` pretends the wheel speed signal is lost for that time window (a dropout, for example a broken sensor) and checks how well the filter copes (whole drive). Wheel speed gone 400 to 480 s (includes the 40 s stop): EKF **1.9 m**, wheel+gyro 6.4 m. Gone 300 to 360 s: EKF **1.5 m**, wheel+gyro 8.7 m. Reason: the EKF can use OpenVINS's speed divided by the kappa it has learned, and it sees the stops. (Earlier numbers were worse because the filter stayed stuck at speed 0 after a stop when the wheel speed was missing; fixed.)
- **Kappa** is about 2 early, 2.5 to 3 around 200 to 260 s, and 1 to 1.3 at the end (uncertainty about ±0.1 to 0.2).
- **Filter check:** it is cautious, not overconfident (average normalised innovation 0.1 to 0.5 per number, where 1 would be exact). 1.7% (`seg_c`) and 5% (whole drive) of OpenVINS's velocity measurements are thrown away as too far off, mostly in the bad first seconds.
- Outputs in the run folder: `ekf.png`, `ekf_metrics.txt`, `ekf_path.csv`, `map_ekf.kml` (yellow = GNSS, magenta = pure OpenVINS, green = EKF) (the `--drop-wheel 400 480` test on the whole drive writes `ekf_dropout.*`; a second window would overwrite it, so only that one is kept). To see the EKF path in Foxglove, run `fuse_ekf.py` first, then `make_foxglove_bag.py` (delete the old `foxglove/` folder first).
- Not done yet: a live ROS node.

- **Everything in one picture:** `python3 vio/scripts/plot_compare.py <run>` draws pure VIO, the EKF and the GNSS ground truth together (`compare.png`, `compare_metrics.txt`): the paths, a zoom on the ground truth, and the error over time. Run `fuse_ekf.py` first, because it reads `ekf_path.csv`.

**Other tests (those runs were deleted, the numbers stay here):**

| Test | Result |
|---|---|
| Whole-drive start with `default` settings (30 to 260 s, vehicle already moving) | complete runaway: 26,039 m for a true 99 m |
| Same part with `moving_start` | stable, 246 m for 99 m (2.5x) |
| `default` on a piece that starts at a 10 s stop (305 to 427 s) | failed: 326 m for a true 48 m (6.8x); a possible reason is the short stop, not tested |
| `default` on the parked end (823 to 980 s) | fine, but the vehicle barely moves |
| Whole drive, IMU low-passed at 5 Hz, `moving_start` (same noise 0.03 / 0.002) | **worse**: 1116 m for a true 208 m (5.4x), 238 m error (unfiltered: 418 m, 55.6 m) |
| Whole drive, IMU low-passed at 5 Hz, noise lowered to 0.01 / 0.001 | **runaway**: 54,905 m, heights up to 9 km |

**IMU noise (accel / gyro), tried on `seg_c`.** It tells OpenVINS how much to trust the IMU, which vibrates a lot:

| Noise | Settings folder | Path (true 44 m) | Error |
|---|---|---|---|
| 0.005 / 0.0004 (too low) | deleted | 199 m | 31.8 m |
| **0.03 / 0.002** (3 runs) | `default` | 54 to 59 m | 2.5 to 4.8 m |
| 0.05 / 0.003 (3 runs) | `noise_0.05_0.003` | 63 to 65 m | 4.3 to 4.9 m |
| 0.07 / 0.004 | deleted | 78 m | 9.2 m |
| 0.1 / 0.005 (too high) | deleted | 544 m | 141 m |

Runs of the same setting differ by about ±1 m, so 0.03 and 0.05 are not clearly different. To recreate a deleted setting, copy a folder and change the two noise lines in its `kalibr_imu_chain.yaml`. The deleted folders are still in git history.

## Known problems

- **IMU noise setting:** too low and the path runs away, too high and the scale is lost.
- **Start-up:** `default` fails when the vehicle already moves at the start; `moving_start` is stable there but less accurate.
- **Scale:** the vehicle drives at a steady speed, so there is almost no acceleration to learn real-world scale from.
- **Camera numbers** are estimated, not calibrated.
- **Data hole:** 591 to 823 s has only images.
