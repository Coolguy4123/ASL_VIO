#!/usr/bin/env python3
"""
Extended Kalman filter (EKF): OpenVINS + wheel speed + gyro  ->  a path with the right scale.

Why: OpenVINS gets the heading and the shape right, but not the distance (it is 1.3 to 2 times
too long). The wheels know the distance. An EKF blends them and says how sure it is.

State (a vehicle on flat ground, in OpenVINS's own frame):
    x = [ px, py, yaw, v, kappa ]
    px, py  position [m]          yaw  heading [rad]          v  true forward speed [m/s]
    kappa   how many times too fast OpenVINS is (2 = OpenVINS says 2x the real speed).
            It is a STATE, so the filter learns it and can follow it as it changes.

Predict (every OpenVINS pose, about 6 times a second):
    the gyro turns the heading, the position moves by v along the heading,
    v and kappa change slowly (random walk).

Update (each one is skipped if its data is missing or looks wrong):
    1. wheel speed               z = v
    2. OpenVINS heading          z = yaw
    3. OpenVINS velocity vector  z = kappa * v * [cos yaw, sin yaw]    (in OpenVINS's units)
Measurement 3 is what ties kappa to v: the wheel speed says what v is, so the ratio is kappa.

GNSS is NOT used by the filter, only to score it, so the score is honest. The filter looks only at the
past (it could run live). It is not pure VIO any more: it uses the wheel speed and the gyro.

    source /opt/ros/humble/setup.bash
    python3 vio/scripts/fuse_ekf.py seg_a_full_moving_start

Test what happens when the wheel speed is missing (here from 400 s to 480 s, which includes a stop).
Without it, a path from wheel speed + gyro has to guess the speed; the EKF can use OpenVINS's speed
divided by the kappa it has learned. Files then get the name ekf_dropout instead of ekf:

    python3 vio/scripts/fuse_ekf.py seg_a_full_moving_start --drop-wheel 400 480

Output, in vio/results/<run>/:
    ekf.png            paths, kappa over time (with its uncertainty), error over time
    ekf_metrics.txt    the numbers, and a consistency check of the filter
    ekf_path.csv       t_s, x_m, y_m, yaw_rad, v_mps, kappa, kappa_std
    map_ekf.kml        GNSS, pure OpenVINS (magenta) and the EKF path (green) for Google Earth
"""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.serialization import deserialize_message

from plot_vs_gnss import KML_GREEN, length, to_lat_lon, write_kml      # helpers we already have

FIRST_IMU_TIME = 1791076700.012597869   # recording start; "t_s" in the csv files counts from here
SPEED_LAG_S = 0.15                      # the logged speed is 0.15 s behind the IMU (Step 3 of DataPreprocess.ipynb)
GYRO_Z_BIAS = -0.0001                   # rad/s, measured while the vehicle was parked

# ---- How much we trust what (standard deviations). Change these to tune the filter. ----
WHEEL_SPEED_STD = 0.03                  # m/s       wheel speed reading
VIO_YAW_STD = np.radians(1.0)           # rad       OpenVINS heading (it comes from the same gyro, so it adds little)
VIO_VELOCITY_STD = 0.2                  # m/s       OpenVINS velocity (in its own, too fast, units)
YAW_NOISE = 0.02                        # rad/sqrt(s)   gyro noise and bias drift
ACCEL_NOISE = 0.1                       # m/s per sqrt(s)  how fast the real speed can change
KAPPA_NOISE = 0.05                      # per sqrt(s)   how fast OpenVINS's scale error may change
GATE = 4.0                              # a measurement more than this many sigmas off is thrown away
MIN_SPEED_FOR_KAPPA = 0.1               # m/s       below this, kappa cannot be measured (both speeds are about 0): skip that update


def wrap(angle):
    """Angle into -pi..pi, so that 359 degrees and -1 degree are close."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------------------------------------ data
def load_vio(run):
    """OpenVINS poses: time, x, y and the heading (where the IMU's x axis points, seen from above)."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=f"vio/results/{run}/poses", storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/ov_msckf/poseimu"]))
    rows = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, PoseWithCovarianceStamped)
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        forward_x = 1 - 2 * (q.y ** 2 + q.z ** 2)
        forward_y = 2 * (q.x * q.y + q.z * q.w)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        rows.append((stamp - FIRST_IMU_TIME, p.x, p.y, np.arctan2(forward_y, forward_x)))
    t, x, y, yaw = np.array(rows).T
    return t, x, y, yaw


def load_gyro():
    """The turned angle so far, from the gyro z axis: lets us ask 'how much did it turn between two times'."""
    imu = np.genfromtxt("episode_2/imu_raw.csv", delimiter=",", names=True)
    rate = imu["angular_velocity_z"] - GYRO_Z_BIAS
    angle = np.r_[0, np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(imu["t_s"]))]
    return imu["t_s"], angle


def load_speed():
    rows = [r for r in csv.DictReader(open("episode_2/unified.csv")) if r["speed_mps"] != ""]
    return np.array([float(r["t_s"]) for r in rows]), np.array([float(r["speed_mps"]) for r in rows])


def wheel_speed_at(time, speed_t, speed):
    """Wheel speed at a time, or None if the log has no reading close to it (the hole, stops in logging...)."""
    time = time + SPEED_LAG_S
    nearest = np.searchsorted(speed_t, time).clip(1, len(speed_t) - 1)
    if min(abs(time - speed_t[nearest - 1]), abs(time - speed_t[nearest])) > 0.3:
        return None
    return float(np.interp(time, speed_t, speed))


# ------------------------------------------------------------------------------------------ EKF
def ekf_update(x, P, residual, H, R, name, stats):
    """One EKF measurement update. A measurement that is too far off (more than GATE sigmas) is ignored."""
    S = H @ P @ H.T + R                                    # how big the residual should be
    d2 = float(residual @ np.linalg.solve(S, residual))    # residual in units of that size, squared
    stats[name]["all"] += 1
    if d2 > GATE ** 2:
        stats[name]["rejected"] += 1
        return x, P
    stats[name]["nis"].append(d2)               # only measurements we used
    K = P @ H.T @ np.linalg.inv(S)                         # how much to believe the measurement
    x = x + K @ residual
    I_KH = np.eye(len(x)) - K @ H
    P = I_KH @ P @ I_KH.T + K @ R @ K.T                    # Joseph form: keeps P symmetric and positive
    x[2] = wrap(x[2])
    return x, P


def run_ekf(t, vx, vy, vyaw, gyro_t, gyro_angle, speed_t, speed):
    n = len(t)
    stats = {name: {"nis": [], "rejected": 0, "all": 0} for name in ("wheel speed", "VIO heading", "VIO velocity")}

    first_speed = wheel_speed_at(t[0], speed_t, speed)
    x = np.array([0.0, 0.0, vyaw[0], first_speed if first_speed is not None else 0.0, 2.0])
    P = np.diag([0.1 ** 2, 0.1 ** 2, np.radians(3) ** 2, 0.2 ** 2, 3.0 ** 2])      # kappa starts as a wide guess

    out = np.zeros((n, 5))
    kappa_std = np.zeros(n)
    out[0], kappa_std[0] = x, np.sqrt(P[4, 4])

    for i in range(1, n):
        dt = t[i] - t[i - 1]
        if dt <= 0:
            out[i], kappa_std[i] = x, np.sqrt(P[4, 4])
            continue

        # ---- predict: the gyro turns us, then we move forward by v * dt along the middle heading ----
        turn = np.interp(t[i], gyro_t, gyro_angle) - np.interp(t[i - 1], gyro_t, gyro_angle)
        mid = x[2] + turn / 2
        v = x[3]
        F = np.eye(5)
        F[0, 2], F[0, 3] = -v * dt * np.sin(mid), dt * np.cos(mid)
        F[1, 2], F[1, 3] = v * dt * np.cos(mid), dt * np.sin(mid)
        x = x + np.array([v * dt * np.cos(mid), v * dt * np.sin(mid), turn, 0.0, 0.0])
        x[2] = wrap(x[2])
        Q = np.diag([0.0, 0.0, YAW_NOISE ** 2 * dt, ACCEL_NOISE ** 2 * dt, KAPPA_NOISE ** 2 * dt])
        P = F @ P @ F.T + Q

        # ---- update 1: wheel speed ----
        z_speed = wheel_speed_at(t[i], speed_t, speed)
        if z_speed is not None:
            H = np.array([[0, 0, 0, 1.0, 0]])
            x, P = ekf_update(x, P, np.array([z_speed - x[3]]), H, np.array([[WHEEL_SPEED_STD ** 2]]), "wheel speed", stats)

        # ---- update 2: OpenVINS heading ----
        H = np.array([[0, 0, 1.0, 0, 0]])
        x, P = ekf_update(x, P, np.array([wrap(vyaw[i] - x[2])]), H, np.array([[VIO_YAW_STD ** 2]]), "VIO heading", stats)

        # ---- update 3: OpenVINS velocity vector = kappa * v * (cos yaw, sin yaw) ----
        z_vel = np.array([(vx[i] - vx[i - 1]) / dt, (vy[i] - vy[i - 1]) / dt])
        yaw, v, kappa = x[2], x[3], x[4]
        predicted = kappa * v * np.array([np.cos(yaw), np.sin(yaw)])
        H = np.array([[0, 0, -kappa * v * np.sin(yaw), kappa * np.cos(yaw), v * np.cos(yaw)],
                      [0, 0, kappa * v * np.cos(yaw), kappa * np.sin(yaw), v * np.sin(yaw)]])
        # Standing still, kappa cannot be measured, so skip this update, BUT only if the wheel speed is there to give the
        # speed. Without it, this update is the only speed information, and it also tells us when we move off.
        if x[3] > MIN_SPEED_FOR_KAPPA or z_speed is None:
            x, P = ekf_update(x, P, z_vel - predicted, H, np.eye(2) * VIO_VELOCITY_STD ** 2, "VIO velocity", stats)

        out[i], kappa_std[i] = x, np.sqrt(P[4, 4])
    return out, kappa_std, stats


def wheel_and_gyro_only(t, yaw0, gyro_t, gyro_angle, speed_t, speed):
    """For comparison: the same path from the wheel speed and the gyro alone (no OpenVINS at all)."""
    xy, yaw, v = [np.zeros(2)], yaw0, 0.0
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        turn = np.interp(t[i], gyro_t, gyro_angle) - np.interp(t[i - 1], gyro_t, gyro_angle)
        z = wheel_speed_at(t[i], speed_t, speed)
        v = z if z is not None else v                       # no reading: keep the last speed
        xy.append(xy[-1] + v * dt * np.array([np.cos(yaw + turn / 2), np.sin(yaw + turn / 2)]))
        yaw += turn
    return np.array(xy)


def rigid_fit(path, target):
    """Rotation and shift that put `path` onto `target` as well as possible (no stretching). Returns a function."""
    mean_p, mean_t = path.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((target - mean_t).T @ (path - mean_p))
    rotation = u @ np.diag([1.0, np.sign(np.linalg.det(u @ vt))]) @ vt
    return lambda points: (rotation @ (points - mean_p).T).T + mean_t


def main():
    parser = argparse.ArgumentParser(description="EKF: OpenVINS + wheel speed + gyro")
    parser.add_argument("run", help="name of a run folder in vio/results")
    parser.add_argument("--drop-wheel", nargs=2, type=float, metavar=("START", "END"),
                        help="pretend the wheel speed is missing between these two times (seconds)")
    args = parser.parse_args()
    run = args.run
    out_dir = Path(f"vio/results/{run}")
    prefix = "ekf_dropout" if args.drop_wheel else "ekf"

    t, vx, vy, vyaw = load_vio(run)
    gyro_t, gyro_angle = load_gyro()
    speed_t, speed = load_speed()
    if args.drop_wheel:                                      # throw away the wheel speed in that time span
        keep = ~((speed_t >= args.drop_wheel[0]) & (speed_t <= args.drop_wheel[1]))
        speed_t, speed = speed_t[keep], speed[keep]
    result, kappa_std, stats = run_ekf(t, vx, vy, vyaw, gyro_t, gyro_angle, speed_t, speed)
    ekf_xy = result[:, :2]
    raw_xy = np.column_stack([vx - vx[0], vy - vy[0]])
    wheel_gyro_xy = wheel_and_gyro_only(t, vyaw[0], gyro_t, gyro_angle, speed_t, speed)

    # ---- Score against GNSS (the filter never saw it) ----
    rows = list(csv.DictReader(open("vio/results/ground_truth_gnss.csv")))
    gnss_t = np.array([float(r["t_s"]) for r in rows])
    gnss_xy = np.array([(float(r["east_m"]), float(r["north_m"])) for r in rows])
    gnss_lat = np.array([float(r["latitude"]) for r in rows])
    gnss_lon = np.array([float(r["longitude"]) for r in rows])
    origin_lat, origin_lon = gnss_lat[0], gnss_lon[0]
    inside = (gnss_t >= t[0]) & (gnss_t <= t[-1])
    gnss_t, gnss_xy, gnss_lat, gnss_lon = gnss_t[inside], gnss_xy[inside], gnss_lat[inside], gnss_lon[inside]

    def at_gnss(path):
        return np.column_stack([np.interp(gnss_t, t, path[:, 0]), np.interp(gnss_t, t, path[:, 1])])

    paths = {"OpenVINS as it is": raw_xy, "EKF (OpenVINS + wheel speed + gyro)": ekf_xy,
             "wheel speed + gyro only (no OpenVINS)": wheel_gyro_xy}
    fits, gaps = {}, {}
    for name, path in paths.items():
        fits[name] = rigid_fit(at_gnss(path), gnss_xy)
        gaps[name] = np.hypot(*(fits[name](at_gnss(path)) - gnss_xy).T)

    gnss_len = length(gnss_xy)
    dropped = f"   WHEEL SPEED MISSING from {args.drop_wheel[0]:.0f} s to {args.drop_wheel[1]:.0f} s" if args.drop_wheel else ""
    lines = [f"run: {run}{dropped}   time range {t[0]:.0f} s to {t[-1]:.0f} s   GNSS path {gnss_len:.0f} m (not used by the filter)"]
    for name, path in paths.items():
        gap = gaps[name]
        lines.append(f"{name:40s} length {length(path):6.0f} m   error vs GNSS: average {gap.mean():.1f} m, "
                     f"RMS {np.sqrt((gap ** 2).mean()):.1f} m, worst {gap.max():.1f} m")
    kappa = result[:, 4]
    lines.append(f"kappa (OpenVINS speed / real speed): start {kappa[0]:.1f} -> {kappa[len(kappa) // 10]:.1f} (10%) -> "
                 f"middle {kappa[len(kappa) // 2]:.2f} -> end {kappa[-1]:.2f}; typical uncertainty +-{np.median(kappa_std):.2f}")
    lines.append("filter check (average normalised innovation of the USED measurements: near 1 per number = consistent):")
    for name, s in stats.items():
        dof = 2 if name == "VIO velocity" else 1
        lines.append(f"   {name:13s} {s['all']} measurements, {s['rejected']} rejected ({100 * s['rejected'] / max(s['all'], 1):.1f}%), "
                     f"average of the used ones {np.mean(s['nis']) / dof:.2f} per number")
    text = "\n".join(lines)
    (out_dir / f"{prefix}_metrics.txt").write_text(text + "\n")
    print(text)

    with open(out_dir / f"{prefix}_path.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_s", "x_m", "y_m", "yaw_rad", "v_mps", "kappa", "kappa_std"])
        for ti, (px, py, yaw, v, k), ks in zip(t, result, kappa_std):
            writer.writerow([f"{ti:.3f}", f"{px:.3f}", f"{py:.3f}", f"{yaw:.4f}", f"{v:.3f}", f"{k:.3f}", f"{ks:.3f}"])

    # ---- Picture ----
    ekf_name = "EKF (OpenVINS + wheel speed + gyro)"
    fig, (ax_paths, ax_kappa, ax_error) = plt.subplots(1, 3, figsize=(17, 5))
    ax_paths.plot(gnss_xy[:, 0], gnss_xy[:, 1], ".", color="gray", markersize=4, label=f"GNSS ({gnss_len:.0f} m)")
    ax_paths.plot(*fits["OpenVINS as it is"](raw_xy).T, color="tab:purple", lw=1, ls="--", label=f"OpenVINS as it is ({length(raw_xy):.0f} m)")
    ax_paths.plot(*fits[ekf_name](ekf_xy).T, color="tab:green", lw=2, label=f"EKF ({length(ekf_xy):.0f} m)")
    ax_paths.set_aspect("equal", adjustable="datalim")
    ax_paths.set_xlabel("east [m]")
    ax_paths.set_ylabel("north [m]")
    ax_paths.set_title(f"{run}: paths")
    ax_paths.legend(fontsize=8)
    ax_kappa.plot(t, kappa, color="tab:blue", label="kappa")
    ax_kappa.fill_between(t, kappa - 2 * kappa_std, kappa + 2 * kappa_std, color="tab:blue", alpha=0.2, label="+- 2 sigma")
    ax_kappa.axhline(1.0, color="gray", ls=":")
    ax_kappa.set_ylim(0, min(max(kappa.max(), 3) * 1.1, 8))
    ax_kappa.set_xlabel("time since start of recording [s]")
    ax_kappa.set_ylabel("kappa (1 = OpenVINS already right)")
    ax_kappa.set_title("How many times too fast OpenVINS is")
    ax_kappa.legend(fontsize=8)
    for name, color in [("OpenVINS as it is", "tab:purple"), (ekf_name, "tab:green"), ("wheel speed + gyro only (no OpenVINS)", "tab:orange")]:
        ax_error.plot(gnss_t, gaps[name], color=color, label=f"{name}: RMS {np.sqrt((gaps[name] ** 2).mean()):.1f} m")
    ax_error.set_xlabel("time since start of recording [s]")
    ax_error.set_ylabel("distance to GNSS [m]")
    ax_error.set_title("Error over time (GNSS itself is 2 to 3 m accurate)")
    ax_error.legend(fontsize=8)
    if args.drop_wheel:
        for ax in (ax_kappa, ax_error):
            ax.axvspan(*args.drop_wheel, color="red", alpha=0.12, label="wheel speed missing")
        ax_error.legend(fontsize=8)
    for ax in (ax_paths, ax_kappa, ax_error):
        ax.grid(True)
    fig.tight_layout()
    fig.savefig(out_dir / f"{prefix}.png", dpi=100)

    # ---- Map file: GNSS (yellow), pure OpenVINS (magenta), EKF (green) ----
    vio_lat, vio_lon = to_lat_lon(fits["OpenVINS as it is"](raw_xy), origin_lat, origin_lon)
    lat, lon = to_lat_lon(fits[ekf_name](ekf_xy), origin_lat, origin_lon)
    summary = (f"{run}: GNSS {gnss_len:.0f} m. Pure OpenVINS {length(raw_xy):.0f} m, RMS error {np.sqrt((gaps['OpenVINS as it is'] ** 2).mean()):.1f} m. "
               f"EKF (wheel speed and gyro) {length(ekf_xy):.0f} m, RMS error {np.sqrt((gaps[ekf_name] ** 2).mean()):.1f} m.")
    write_kml(out_dir / f"map_{prefix}.kml", run, summary, gnss_lat, gnss_lon, vio_lat, vio_lon,
              vio_name="OpenVINS only (pure VIO)", extra_lines=[("EKF: OpenVINS + wheel speed + gyro", KML_GREEN, lat, lon)])
    print(f"saved {out_dir}/{prefix}.png, {prefix}_metrics.txt, {prefix}_path.csv and map_{prefix}.kml")


if __name__ == "__main__":
    main()
