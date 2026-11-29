#!/usr/bin/env python3
"""
Make one bag for Foxglove that shows the OpenVINS path, the GNSS "ground truth" path and (if it exists)
the EKF path (OpenVINS + wheel speed + gyro, from fuse_ekf.py) together.

Foxglove cannot draw a CSV in its 3D panel, so we put the GNSS path into a copy of the results bag
as a normal path message (topic /ground_truth/path).

The two paths use different coordinate systems: OpenVINS starts at (0, 0) facing an arbitrary
direction, GNSS is east/north. So we rotate and shift the GNSS path to lie as close as possible
to the OpenVINS path. We do NOT scale it, so a wrong OpenVINS scale stays visible.
The EKF path is first lined up with GNSS (rotate + shift only), then moved into the OpenVINS frame
with the same transform as GNSS, so all three paths sit in one picture.

Steps:
    python3 vio/scripts/make_ground_truth.py                      (once: makes the GNSS csv)
    python3 vio/scripts/fuse_ekf.py seg_c_auto                    (optional: makes ekf_path.csv)
    source /opt/ros/humble/setup.bash
    python3 vio/scripts/make_foxglove_bag.py seg_c_auto

Output: vio/results/<run>/foxglove/   (open foxglove/foxglove_0.db3 in Foxglove)
In the 3D panel (display frame "global") turn on /ov_msckf/pathimu (VIO), /ground_truth/path (GNSS) and /viwo_ekf/path (EKF).
"""
import csv
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.serialization import deserialize_message, serialize_message

FIRST_IMU_TIME = 1791076700.012597869   # recording start; "t_s" in the csv files counts from here
UPDATE_EVERY_S = 1.0                    # the GNSS and EKF paths grow: a longer path is written every second
POINT_SPACING_S = 0.5                   # ... with one point every 0.5 s (keeps the bag small)


def open_reader(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    return reader


def rigid_fit(a, b):
    """Rotation r and shift s so that  r @ a + s  is as close as possible to b (no scaling)."""
    mean_a, mean_b = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((b - mean_b).T @ (a - mean_a))
    r = u @ np.diag([1.0, np.sign(np.linalg.det(u @ vt))]) @ vt
    return r, mean_b - r @ mean_a


def make_path_message(xy, stamp_ns):
    msg = PathMsg()
    msg.header.frame_id = "global"
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    for x, y in xy:
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
    return msg


def main():
    run = sys.argv[1]
    results = Path(f"vio/results/{run}")
    out_dir = results / "foxglove"
    if out_dir.exists():
        raise SystemExit(f"{out_dir} already exists - delete it first if you want to make it again.")

    # ---- 1) First pass: OpenVINS positions, and the time range of the bag ---------------------
    reader = open_reader(results / "poses")
    topics = reader.get_all_topics_and_types()
    ov_time, ov_xy, ov_bag_ns, first_ns, last_ns = [], [], [], None, None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        first_ns = t_ns if first_ns is None else first_ns
        last_ns = t_ns
        if topic == "/ov_msckf/poseimu":
            msg = deserialize_message(data, PoseWithCovarianceStamped)
            ov_time.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - FIRST_IMU_TIME)
            ov_xy.append((msg.pose.pose.position.x, msg.pose.pose.position.y))
            ov_bag_ns.append(t_ns)
    ov_time, ov_xy, ov_bag_ns = np.array(ov_time), np.array(ov_xy), np.array(ov_bag_ns)

    # ---- 2) The GNSS ground truth, cut to the time OpenVINS was running --------------------------
    rows = list(csv.DictReader(open("vio/results/ground_truth_gnss.csv")))
    gt_t = np.array([float(r["t_s"]) for r in rows])
    gt_en = np.array([(float(r["east_m"]), float(r["north_m"])) for r in rows])
    inside = (gt_t >= ov_time[0]) & (gt_t <= ov_time[-1])
    gt_t, gt_en = gt_t[inside], gt_en[inside]

    # ---- 3) Rotate and shift the GNSS path into OpenVINS's frame ---------------------------------
    ov_at_gt = np.column_stack([np.interp(gt_t, ov_time, ov_xy[:, 0]), np.interp(gt_t, ov_time, ov_xy[:, 1])])
    r, s = rigid_fit(ov_at_gt, gt_en)                  # OpenVINS -> GNSS
    gt_in_ov_frame = (r.T @ (gt_en - s).T).T           # GNSS -> OpenVINS frame
    error = np.hypot(*(ov_at_gt - gt_in_ov_frame).T)
    ov_len = np.hypot(np.diff(ov_xy[:, 0]), np.diff(ov_xy[:, 1])).sum()
    gt_len = np.hypot(np.diff(gt_in_ov_frame[:, 0]), np.diff(gt_in_ov_frame[:, 1])).sum()
    print(f"OpenVINS path {ov_len:.0f} m, GNSS path {gt_len:.0f} m, average gap after lining up {error.mean():.1f} m")

    # ---- 3b) The EKF path (optional), moved into the OpenVINS frame via GNSS ----------------------
    ekf_in_ov_frame = None
    if (results / "ekf_path.csv").exists():
        ekf = list(csv.DictReader(open(results / "ekf_path.csv")))
        ekf_t = np.array([float(r["t_s"]) for r in ekf])
        ekf_xy = np.array([(float(r["x_m"]), float(r["y_m"])) for r in ekf])
        ekf_at_gt = np.column_stack([np.interp(gt_t, ekf_t, ekf_xy[:, 0]), np.interp(gt_t, ekf_t, ekf_xy[:, 1])])
        r_e, s_e = rigid_fit(ekf_at_gt, gt_en)         # EKF -> GNSS
        ekf_in_gnss = (r_e @ ekf_xy.T).T + s_e
        ekf_in_ov_frame = (r.T @ (ekf_in_gnss - s).T).T
        print("EKF path added")
    else:
        print("ekf_path.csv not found: run fuse_ekf.py first if you want the EKF path in the bag")

    # ---- 4) Second pass: copy everything, and add the ground-truth path -------------------------
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(out_dir), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    for topic in topics:
        writer.create_topic(topic)
    writer.create_topic(rosbag2_py.TopicMetadata("/ground_truth/path", "nav_msgs/msg/Path", "cdr", ""))

    if ekf_in_ov_frame is not None:
        writer.create_topic(rosbag2_py.TopicMetadata("/viwo_ekf/path", "nav_msgs/msg/Path", "cdr", ""))

    # The GNSS and EKF paths grow with time, like the OpenVINS path does: at second T of the recording we write
    # the part of each path that is older than T. T is turned into bag time using the OpenVINS poses.
    seconds = np.arange(ov_time[0], ov_time[-1], UPDATE_EVERY_S)
    write_ns = np.interp(seconds, ov_time, ov_bag_ns).astype(np.int64)
    growing = [("/ground_truth/path", gt_t, gt_in_ov_frame)]
    if ekf_in_ov_frame is not None:
        growing.append(("/viwo_ekf/path", ekf_t, ekf_in_ov_frame))

    def path_until(times, xy, second):
        """Points older than `second`, one every POINT_SPACING_S, always including the newest one."""
        n = int(np.searchsorted(times, second))
        if n == 0:
            return None
        keep = np.unique(np.r_[np.searchsorted(times[:n], np.arange(times[0], times[n - 1], POINT_SPACING_S)), n - 1])
        return xy[keep]

    next_write = 0
    reader = open_reader(results / "poses")
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        while next_write < len(seconds) and write_ns[next_write] <= t_ns:
            for name, times, xy in growing:
                points = path_until(times, xy, seconds[next_write])
                if points is not None:
                    writer.write(name, serialize_message(make_path_message(points, int(write_ns[next_write]))), int(write_ns[next_write]))
            next_write += 1
        writer.write(topic, data, t_ns)
    print(f"Saved {out_dir}  (open foxglove_0.db3 in Foxglove)")


if __name__ == "__main__":
    main()
