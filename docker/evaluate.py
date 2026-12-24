#!/usr/bin/env python3
"""Score the trajectories of run_demo.sh against Tables I and II of the paper.

evaluate.py <data> <out> <mode> <sequence>...
NTU VIRAL: ATE RMSE computed by evo (rigid alignment), as in Table I. The second value moves the estimate to the
prism that the total station tracks (0.41 m from the LiDAR); the paper does not mention this distance.
HIT-TIB: distance between the first and the last position, as in Table II.
"""
import csv
import os
import sys

import numpy as np
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface

TABLE_1 = {"eee_01": 0.294, "eee_02": 0.198, "eee_03": 0.231, "rtp_01": 3.701, "rtp_02": 0.512, "rtp_03": 0.360}
TABLE_2 = {"hall": 0.050, "parking": 0.054, "corridor": 0.058}
ATE_FACTOR = 1.25
END_TO_END_MAX = 0.1
# Official body-to-prism translation minus the body-to-LiDAR translation (identity rotation) of NTU VIRAL.
LIDAR_TO_PRISM = np.array([-0.293656, -0.012288, -0.273095]) - np.array([-0.05, 0.0, 0.055])


def read_leica(path):
    """Read ground_truth.csv; the position of the prism has no measured orientation."""
    with open(path, newline="") as handle:
        rows = {int(r["field.header.stamp"]): [float(r["field.pose.position." + a]) for a in "xyz"]
                for r in csv.DictReader(handle)}
    stamps = np.array(sorted(rows))
    xyz = np.array([rows[s] for s in stamps])
    return PoseTrajectory3D(xyz, np.tile([1.0, 0, 0, 0], (len(xyz), 1)), stamps * 1e-9)


def ate(reference, estimate):
    """RMSE of the position after rigid alignment, and the number of pairs (evo defaults, 0.01 s)."""
    ref, est = sync.associate_trajectories(reference, estimate)
    est.align(ref, correct_scale=False)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, est))
    return ape.get_statistic(metrics.StatisticsType.rmse), ref.num_poses


def main():
    data, out, mode = sys.argv[1:4]
    passed = True
    for name in sys.argv[4:]:
        folder = os.path.join(out, mode, name)
        estimate = file_interface.read_tum_trajectory_file(os.path.join(folder, "odometry.txt"))
        with open(os.path.join(folder, "scans.txt")) as handle:
            scans, expected = (int(v) for v in handle.read().split())
        xyz = estimate.positions_xyz
        length = np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()
        text = "%s %-8s %d scans, %d of %d poses, path %.1f m" % (
            mode, name, scans, len(xyz), expected, length)
        complete = len(xyz) == expected
        if name in TABLE_1:
            reference = read_leica(os.path.join(data, name + "_ground_truth.csv"))
            moved = PoseTrajectory3D(
                np.array([p[:3, 3] + p[:3, :3] @ LIDAR_TO_PRISM for p in estimate.poses_se3]),
                estimate.orientations_quat_wxyz, estimate.timestamps)
            compensated, _ = ate(reference, moved)
            value, pairs = ate(reference, estimate)
            limit = ATE_FACTOR * TABLE_1[name]
            good = value <= limit
            text += ", ATE RMSE %.3f m (Table I: %.3f, limit %.3f, %d pairs), at the prism %.3f m" % (
                value, TABLE_1[name], limit, pairs, compensated)
        else:
            value = np.linalg.norm(xyz[-1] - xyz[0])
            good = value < END_TO_END_MAX
            text += ", end to end %.3f m" % value
            if name in TABLE_2:
                text += " (Table II: %.3f, limit %.1f)" % (TABLE_2[name], END_TO_END_MAX)
            else:
                good = True  # not in a table of the paper
        good = good and complete
        passed = passed and good
        print("[demo] %s: %s" % (text, "ok" if good else "NOT ok"))
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))


if __name__ == "__main__":
    main()
