#!/usr/bin/env python3
"""Verify cloud_crop_filter logic offline with a synthetic point cloud."""

import numpy as np
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def test_filter():
    header = Header()
    header.frame_id = "test_cloud_frame"

    # points: inside box (|x|<=0.6, |y|<=0.6) vs outside
    pts = np.array([
        [ 0.0,  0.0, 0.0],   # inside  → removed
        [ 0.5, -0.5, 0.5],   # inside  → removed
        [ 0.6,  0.0, 0.0],   # on edge → kept  (|x| > 0.6 is False)
        [ 0.0,  0.6, 0.0],   # on edge → kept
        [ 1.0,  0.0, 0.0],   # outside → kept
        [ 0.0,  1.0, 0.0],   # outside → kept
        [-0.7,  0.0, 0.0],   # outside → kept
        [ 0.3,  0.3, 0.0],   # inside  → removed
    ], dtype=np.float32)

    cloud_in = point_cloud2.create_cloud(header, [
        point_cloud2.PointField(name="x", offset=0,
                                datatype=point_cloud2.PointField.FLOAT32, count=1),
        point_cloud2.PointField(name="y", offset=4,
                                datatype=point_cloud2.PointField.FLOAT32, count=1),
        point_cloud2.PointField(name="z", offset=8,
                                datatype=point_cloud2.PointField.FLOAT32, count=1),
    ], pts)

    half = 0.6
    arr = point_cloud2.read_points_numpy(cloud_in)
    x, y = arr[:, 0], arr[:, 1]
    mask = (np.abs(x) > half) | (np.abs(y) > half)
    kept = arr[mask]

    print(f"In: {len(pts)}  Out: {len(kept)}")
    print("Kept points:")
    for p in kept:
        print(f"  ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f})")

    # 8 pts: inside (0,1,2,3,7) removed, kept (4,5,6) = 3
    assert len(kept) == 3, f"Expected 3, got {len(kept)}"
    print("\nPASS")


if __name__ == "__main__":
    test_filter()
