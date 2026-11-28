# scripts

Run all of them from the project folder (`ASL_VIO`). Each file starts with a comment that explains how to use it.

| Script | What it does |
|---|---|
| `find_stops.py` | Lists the times the vehicle stood still: good places to start a run |
| `make_bag.py` | CSV logs + images -> ROS 2 bag (fixes image time, removes lens distortion; optional `--imu-lowpass HZ` removes IMU vibration) |
| `run_openvins.sh` | Plays a bag through OpenVINS, saves the results, **then runs the GNSS comparison automatically** (`plot_vs_gnss.py`, `make_foxglove_bag.py`) |
| `plot_vs_gnss.py` | Picture (`vs_gnss.png`), numbers (`metrics.txt`) and a map file (`map.kml`, for Google Earth): OpenVINS path vs GNSS, and the error over time |
| `make_foxglove_bag.py` | Result bag + ground-truth path + EKF path (if `ekf_path.csv` exists), to view in Foxglove |
| `make_ground_truth.py` | GNSS -> clean ground-truth csv (made automatically if missing) |
| `check_run.py` | Compares OpenVINS speed with the logged speed (should be 1.0) |
| `fuse_ekf.py` | Extended Kalman filter: OpenVINS + wheel speed + gyro, with the scale error as a state, scored against GNSS (not pure VIO). `--drop-wheel START END` tests a missing wheel speed. Writes `ekf.png`, metrics, a csv and a KML |
| `plot_compare.py` | One picture with pure VIO, the EKF and the ground truth (paths, zoom, error over time). Run `fuse_ekf.py` first |
| `rescale_path.py` | Fixes the scale of a path using the logged speed (not pure VIO) |
