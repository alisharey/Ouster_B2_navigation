#!/usr/bin/env python3
"""Print the last valid OSF lidar pose as x,y,z,roll,pitch,yaw."""

import math
import sys

import numpy as np
from ouster.sdk import open_source


def rotation_to_rpy(rotation):
    pitch = math.asin(max(-1.0, min(1.0, -float(rotation[2, 0]))))
    if abs(math.cos(pitch)) > 1.0e-8:
        roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
        yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    else:
        roll = math.atan2(-float(rotation[1, 2]), float(rotation[1, 1]))
        yaw = 0.0
    return tuple(math.degrees(value) for value in (roll, pitch, yaw))


def main():
    if len(sys.argv) != 2:
        raise SystemExit(f"usage: {sys.argv[0]} MAP.osf")

    source = open_source(sys.argv[1], sensor_idx=-1)
    last_pose = None
    try:
        for scan_set in source:
            for scan in scan_set:
                if scan is None:
                    continue
                column = scan.get_last_valid_column()
                if column >= 0:
                    pose = np.asarray(scan.pose[column], dtype=float)
                    if pose.shape == (4, 4) and np.isfinite(pose).all():
                        last_pose = pose
    finally:
        if hasattr(source, "close"):
            source.close()

    if last_pose is None:
        raise SystemExit("OSF contains no valid lidar pose")

    roll, pitch, yaw = rotation_to_rpy(last_pose[:3, :3])
    values = (*last_pose[:3, 3], roll, pitch, yaw)
    print(",".join(f"{float(value):.9f}" for value in values))


if __name__ == "__main__":
    main()
