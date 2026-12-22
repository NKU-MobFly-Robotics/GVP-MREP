#!/usr/bin/env python3
"""Write a headless copy of an upstream murder_swarm_<world>.launch file.

Changes: RViz nodes removed, gui off, drone_num from the command line, statistics written to a
directory of our choice instead of /home/charliedog/..., optional block_map/vis_mode.
All other nodes and parameters are the upstream ones.
"""
import argparse
import xml.etree.ElementTree as ET


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--drones", type=int, required=True)
    ap.add_argument("--stats-dir", required=True)
    ap.add_argument("--vis-mode", choices=["true", "false"], default="false")
    args = ap.parse_args()

    tree = ET.parse(args.src)
    root = tree.getroot()
    for node in list(root.findall("node")):
        if node.get("pkg") == "rviz":
            root.remove(node)
    for arg in root.findall("arg"):
        if arg.get("name") == "gui":
            arg.set("default", "false")
        if arg.get("name") == "drone_num":
            arg.set("value", str(args.drones))
    # Later definitions win over the <rosparam> files loaded inside the included launch files.
    nodes = ["ground_node"] + ["murder_%d" % i for i in range(1, args.drones + 1)]
    for name in nodes:
        ET.SubElement(root, "param", name="/%s/Computation/dir" % name,
                      value=args.stats_dir, type="str")
        ET.SubElement(root, "param", name="/%s/block_map/vis_mode" % name,
                      value=args.vis_mode, type="bool")
    tree.write(args.dst)


if __name__ == "__main__":
    main()
