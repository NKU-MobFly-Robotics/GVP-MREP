#!/usr/bin/env python3
"""Evaluate one trial from the authors' statistics files and compare it with Table I of the paper.

Exploration time: first time the ground station's merged map holds 95 % of the explored volume at
which the curves of Fig. 7 level off. Communication: the authors' counters (bytes received), summed
over the UAVs, at that time. Planning and partition time: the authors' timers.
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import statistics

# Table I, "Proposed": time (s), cooperation (MB), mapping (MB), partition (ms), planning (ms)
PAPER = {
    ("maze4", 3): (94.5, 2.32, 1.69, 0.17, 3.39), ("maze4", 5): (69.8, 5.79, 2.56, 0.20, 3.61),
    ("maze4", 10): (57.4, 21.72, 5.91, 0.23, 4.14), ("maze3", 3): (202.6, 4.44, 3.78, 0.23, 3.54),
    ("maze3", 5): (148.2, 10.86, 5.65, 0.23, 3.37), ("maze3", 10): (118.4, 39.32, 11.94, 0.34, 4.13),
}
PLATEAU = {"maze4": 2370.0, "maze3": 4750.0}  # m^3, read from Fig. 7(c) and 7(d)
TIME_TOL, COMM_TOL = 1.2, 0.3
MB = 1e6


def column(path):
    if not os.path.exists(path):
        return []
    values = []
    with open(path) as handle:
        for line in handle:
            try:
                values.append(float(line))
            except ValueError:  # "volume:123" summary lines written at exit
                break
    return values


def series(folder, name, uav):
    return list(zip(column(os.path.join(folder, "%s_t%d.txt" % (name, uav))),
                    column(os.path.join(folder, "%s%d.txt" % (name, uav)))))


def value_at(points, when):
    best = 0.0
    for stamp, value in points:
        if stamp > when:
            break
        best = value
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--drones", type=int, required=True)
    ap.add_argument("--stats-dir", required=True)
    ap.add_argument("--csv", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--limit", type=float, required=True)
    ap.add_argument("--label", default="trial")
    ap.add_argument("--json")
    args = ap.parse_args()

    folders = {}
    for path in glob.glob(os.path.join(args.stats_dir, str(args.drones), "*")):
        folders[int(path.rsplit("_", 1)[1])] = path
    target = 0.95 * PLATEAU[args.world]
    volume = series(folders[0], "volume", 0)
    t95 = next((t for t, v in volume if v >= target), None)
    final = max((v for t, v in volume if t <= args.limit), default=0.0)
    when = t95 if t95 is not None else args.limit

    uavs = range(1, args.drones + 1)
    # channel names as in the yaml file; "job" counts DTG answers + jobs and "state" the states
    coop_names = ["DTG", "pose", "traj", "job", "state"]
    coop = {n: sum(value_at(series(folders[i], n, i), when) for i in uavs) / MB for n in coop_names}
    coop_end = sum(value_at(series(folders[i], n, i), args.limit) for i in uavs for n in coop_names) / MB
    coop_ground = sum(value_at(series(folders[0], n, 0), when) for n in coop_names) / MB
    mapping = (value_at(series(folders[0], "map", 0), when)
               + sum(value_at(series(folders[i], "mapreq", i), when) for i in uavs)) / MB
    mapping_end = (value_at(series(folders[0], "map", 0), args.limit)
                   + sum(value_at(series(folders[i], "mapreq", i), args.limit) for i in uavs)) / MB
    part = [1e3 * v for i in uavs for v in column(os.path.join(folders[i], "gvp%d.txt" % i))]
    plan = [1e3 * v for i in uavs for n in ("local", "global")
            for v in column(os.path.join(folders[i], "%s%d.txt" % (n, i)))]

    with open(args.csv) as handle:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(handle)]
    moving = [r for r in rows if r["sim"] > 0 and r["stat_t"] >= 5.0]  # skip the start of Gazebo
    rtf = float("nan")
    rtf_min = float("nan")
    if len(moving) > 60:
        rtf = (moving[-1]["sim"] - moving[0]["sim"]) / (moving[-1]["wall"] - moving[0]["wall"])
        rtf_min = min((b["sim"] - a["sim"]) / (b["wall"] - a["wall"])
                      for a, b in zip(moving, moving[50:]))
    lengths, falls, sim95 = [], [], None
    if t95 is not None:
        sim95 = next((r["sim"] for r in rows if r["stat_t"] >= t95), None)
    for i in uavs:
        pts = [(r["x%d" % i], r["y%d" % i], r["z%d" % i], r["tilt%d" % i], r["stat_t"]) for r in moving
               if not math.isnan(r["x%d" % i])]
        lengths.append(sum(math.dist(a[:3], b[:3]) for a, b in zip(pts, pts[1:]) if b[4] <= when))
        flown = False
        for p in pts:
            flown = flown or p[2] > 0.7
            if flown and (p[2] < 0.15 or p[3] > 80):
                falls.append("%d@%.0fs" % (i, p[4]))
                break
    with open(args.log, errors="replace") as handle:
        died = sorted(set(re.findall(r"\[([\w/]+)-\d+\] process has died", handle.read())))

    ref = PAPER.get((args.world, args.drones))
    result = dict(label=args.label, t95=t95, t95_sim=sim95, final_volume=final, coop=sum(coop.values()),
                  coop_parts=coop, coop_ground=coop_ground, mapping=mapping,
                  coop_end=coop_end, mapping_end=mapping_end,
                  partition_ms=statistics.mean(part) if part else None,
                  planning_ms=statistics.mean(plan) if plan else None, plans=len(plan),
                  rtf=rtf, rtf_min5s=rtf_min, path=lengths, falls=falls, died=died)
    ok_time = t95 is not None and t95 <= TIME_TOL * ref[0]
    ok_coop = abs(result["coop"] / ref[1] - 1) <= COMM_TOL
    ok_map = abs(mapping / ref[2] - 1) <= COMM_TOL
    result["pass"] = bool(ok_time and ok_coop and ok_map)
    print("[trial] %s: %s  t95=%s s (paper %.1f, limit %.1f)  cooperation=%.2f MB (paper %.2f)  "
          "mapping=%.2f MB (paper %.2f)  partition=%.2f ms (paper %.2f)  planning=%.2f ms (paper %.2f)"
          % (args.label, "PASS" if result["pass"] else "FAIL",
             "%.1f" % t95 if t95 is not None else "not reached", ref[0], TIME_TOL * ref[0],
             result["coop"], ref[1], mapping, ref[2], result["partition_ms"] or -1, ref[3],
             result["planning_ms"] or -1, ref[4]))
    print("[trial] %s: volume %.0f m^3 at the end (target %.0f)  real-time factor %.2f (min over 5 s %.2f)"
          "  sim time at t95 %s  path %s m  fell/flipped: %s  died: %s"
          % (args.label, final, target, rtf, rtf_min, "%.1f s" % sim95 if sim95 else "-",
             "/".join("%.0f" % v for v in lengths), ",".join(falls) or "none", ",".join(died) or "none"))
    if args.json:
        with open(args.json, "w") as handle:
            json.dump(result, handle, indent=1)
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
