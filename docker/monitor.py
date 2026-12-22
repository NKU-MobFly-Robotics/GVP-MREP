#!/usr/bin/env python3
"""Record one trial: simulated and wall time, UAV poses and the ground station's explored volume.

Stops when the ground node's own statistics clock (the authors' ComputationStatistician, seconds
since the node started) reaches the time limit of the paper, or when nothing is alive any more.
"""
import argparse
import csv
import glob
import math
import os
import time

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


def last_line(path):
    try:
        with open(path) as handle:
            lines = handle.read().split()
        return float(lines[-1]) if lines else 0.0
    except (OSError, ValueError):
        return 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drones", type=int, required=True)
    ap.add_argument("--stats-dir", required=True)
    ap.add_argument("--limit", type=float, required=True)
    ap.add_argument("--csv", required=True)
    args = ap.parse_args()

    state = {"volume": 0.0}
    pose = {}

    def odom_cb(msg, uav):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        pose[uav] = (p.x, p.y, p.z, tilt)

    def vol_cb(msg):
        state["volume"] = msg.data

    rospy.init_node("gvp_monitor", disable_signals=True)
    for i in range(1, args.drones + 1):
        rospy.Subscriber("/firefly%d/ground_truth/odometry" % i, Odometry, odom_cb, i, queue_size=1)
    rospy.Subscriber("/ground_node/block_map/stat_v", Float32, vol_cb, queue_size=1)

    start = time.time()
    with open(args.csv, "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["wall", "sim", "stat_t", "volume"]
                     + ["%s%d" % (c, i) for i in range(1, args.drones + 1)
                        for c in ("x", "y", "z", "tilt")])
        while time.time() - start < args.limit + 120:
            files = glob.glob(os.path.join(args.stats_dir, str(args.drones), "*_0", "volume_t0.txt"))
            stat_t = last_line(files[0]) if files else 0.0
            row = [round(time.time() - start, 3), rospy.Time.now().to_sec(), stat_t, state["volume"]]
            for i in range(1, args.drones + 1):
                row += [round(v, 4) for v in pose.get(i, (float("nan"),) * 4)]
            out.writerow(row)
            handle.flush()
            if stat_t >= args.limit:
                break
            time.sleep(0.1)


if __name__ == "__main__":
    main()
