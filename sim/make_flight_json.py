#!/usr/bin/env python3
"""Turn a recorded ROS 2 flight into the data the 3D viewer reads.

    cd ros2_ws && source env.sh
    ros2 launch px1_ros flight.launch.py &
    python record_video.py            # writes results/ros2_track.npy
    cd .. && python3 sim/make_flight_json.py

The track holds time, position and attitude at the physics rate. The viewer
wants 60 Hz, so this decimates and rounds. Attitude is carried through as the
measured quaternion rather than reconstructed from the path, which is what the
older orthographic viewer had to do.
"""
import json
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRACK = os.path.join(ROOT, "results", "ros2_track.npy")
OUT = os.path.join(ROOT, "results", "flight.json")
FPS = 60.0

# These must match the model the flight was flown in and the map the planner
# was given: sim/quadrotor_wall.xml and planner_node's boxes.
WALLS = [{"pos": [0, -2.75, 1.5], "size": [0.25, 3.25, 1.5]},
         {"pos": [0, 3.75, 1.5], "size": [0.25, 2.25, 1.5]}]
WAYPOINTS = [[-3.0, -1.0, 1.2], [-0.38, 1.12, 1.12],
             [0.62, 1.12, 1.12], [3.12, 3.12, 1.12]]
PLAN = {"waypoints": 4, "length_m": 7.40,
        "expanded": 424, "generated": 1131, "cells": 3500}


def main():
    if not os.path.exists(TRACK):
        raise SystemExit(f"no track at {TRACK}\n"
                         f"  record one first: cd ros2_ws && python record_video.py")
    t = np.load(TRACK)
    keep = np.unique(np.searchsorted(t[:, 0], np.arange(0, t[-1, 0], 1 / FPS)))
    d = t[keep[keep < len(t)]]

    data = {
        "dt": 1 / FPS,
        "n": len(d),
        "t": [round(float(v), 3) for v in d[:, 0]],
        "pos": [[round(float(v), 4) for v in r] for r in d[:, 1:4]],
        "quat": [[round(float(v), 5) for v in r] for r in d[:, 4:8]],
        "waypoints": WAYPOINTS,
        "walls": WALLS,
        "pad": [3.12, 3.12],
        "plan": PLAN,
    }
    with open(OUT, "w") as f:
        json.dump(data, f, separators=(",", ":"))
    print(f"  wrote {OUT}  ({len(d)} poses, {os.path.getsize(OUT)//1024} KB)")


if __name__ == "__main__":
    main()
