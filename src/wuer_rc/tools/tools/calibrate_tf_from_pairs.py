#!/usr/bin/env python3
"""
Calibrate map→field TF from pairs of (baselink_map, theoretical_field).

Usage:
  1. 把机器人放到已知的 field 坐标点上 (比如 (0.45, -0.85) 对着 yaw=90°)
  2. 读取当前 baselink 在 map 系下的坐标:
       ros2 run tf2_ros tf2_echo map base_link --once | head -5
     或者看 /navigation/robot_pose_map (x, y 只取前两项)
  3. 把 (map_x, map_y, field_x, field_y) 填入下面的 pairs 列表
  4. 多采几个点 (至少 2 个), 运行本脚本: python3 calibrate_tf_from_pairs.py
"""

import numpy as np
import math

# ============================================================
# 填入你的采样点: (map_x, map_y, field_x, field_y)
# 至少 2 个点, 越多越准
# ============================================================
pairs = [
    #
    # xc:
    (-0.0723,0.0026,0.400,1.400),
    (10.9800,-4.2530,11.600,5.600),
    # (-4.015,-0.389,11.600,5.600),
    # (-3.312,3.875,10.842,1.328),
    # (-2.954,1.821,10.495,3.475)
    # # chang3
    # (-2.235,-0.344,11.400,-1.200),
    # (-2.694,-0.712,10.800,-1.200),
    # (-2.311,-1.186,10.200,-1.800),
    # (-2.789,-1.590,10.200,-1.800),
    # (-3.182,-1.126,10.200,-1.200)
    # #chang1"""
    # (-0.003,-0.026,0.400,-1.400),
    # (-2.402,0.383,2.800,-1.801),
    # (-2.394,1.527,2.800,-2.940),
    # (-2.380,2.618,2.800,-4.043),
    # (-3.195,3.775,3.630,-5.200),
    # (-3.397,-0.606,3.799,-0.800)
    # 示例 (map 系数值, field 系理论值):
    #512map"""
    #
    # (-2.094,2.815,2.600,-3.000),   # area1 目标1, yaw=90°
    # (-0.403,2.813,2.800,-1.800),
    # (2.018,2.818,2.800,-4.200)# 同一个 field 点, 不同 map 位置
    # ... 加更多点
    
]

# ============================================================
# SVD 求解刚体变换: field = Rot(θ) * (map + offset)
#   其中 offset = (offset_x, offset_y), θ = offset_yaw
#
# 推导:
#   P_map + offset = Rot(-θ) * P_field
#   即 P_map = Rot(-θ) * P_field - offset
#
#   令 P_map = R * P_field + t
#   则 R = Rot(-θ) = [[cos(θ), sin(θ)], [-sin(θ), cos(θ)]]
#      t = -offset = (-offset_x, -offset_y)
#
#   所以: offset_yaw = θ = atan2(R[0,1], R[0,0])
#         offset = -t
# ============================================================

def solve(pairs):
    """返回 (offset_x, offset_y, offset_yaw_deg)"""
    n = len(pairs)
    if n < 2:
        raise ValueError(f"至少需要 2 个点, 当前 {n} 个")

    # 提取点集
    map_pts    = np.array([[px, py] for px, py, _, _ in pairs])    # (n, 2)
    field_pts  = np.array([[px, py] for _, _, px, py in pairs])    # (n, 2)

    # 1. 中心化
    centroid_map   = np.mean(map_pts,   axis=0)   # (2,)
    centroid_field = np.mean(field_pts, axis=0)   # (2,)

    map_c   = map_pts   - centroid_map     # (n, 2)
    field_c = field_pts - centroid_field   # (n, 2)

    # 2. 协方差矩阵 H = sum(field_c_i * map_c_i^T)  →  (2, 2)
    H = np.zeros((2, 2))
    for i in range(n):
        H += np.outer(field_c[i], map_c[i])

    # 3. SVD
    U, _, Vt = np.linalg.svd(H)

    # 4. 旋转矩阵 R (field→map)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        # 反射修正
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    # 5. 平移 t = centroid_map - R * centroid_field
    t = centroid_map - R @ centroid_field   # (2,)

    # 6. 提取参数
    # R = Rot(-offset_yaw) = [[cos(θ), sin(θ)], [-sin(θ), cos(θ)]]
    # 其中 θ = offset_yaw
    offset_yaw = math.atan2(R[0, 1], R[0, 0])   # rad
    offset_yaw_deg = math.degrees(offset_yaw)

    offset_x = -t[0]
    offset_y = -t[1]

    # 残差
    residuals = []
    for (mx, my, fx, fy) in pairs:
        mp = np.array([mx, my])
        fp = np.array([fx, fy])
        fp_pred = R.T @ (mp + np.array([offset_x, offset_y]))
        err = np.linalg.norm(fp - fp_pred)
        residuals.append(err * 1000)  # mm

    return offset_x, offset_y, offset_yaw_deg, residuals


def main():
    offset_x, offset_y, offset_yaw_deg, residuals = solve(pairs)

    print("=" * 60)
    print(f"  采样点数: {len(pairs)}")
    print(f"  offset_x:  {offset_x:.4f} m  ({offset_x*1000:.1f} mm)")
    print(f"  offset_y:  {offset_y:.4f} m  ({offset_y*1000:.1f} mm)")
    print(f"  offset_yaw: {offset_yaw_deg:.2f}°")
    print()
    print("  逐点残差 (mm):")
    for i, r in enumerate(residuals):
        print(f"    点{i+1}: {r:.1f} mm")
    print()
    print("  对应 mapper_vision.yaml 中:")
    print(f"    target_offset:")
    print(f"      x: {offset_x:.3f}")
    print(f"      y: {offset_y:.3f}")
    print(f"      yaw: {offset_yaw_deg:.1f}")
    print("=" * 60)


if __name__ == "__main__":
    main()
