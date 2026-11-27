"""基础作业完成前两个函数，进阶作业完成第三个函数。距离 m，角度 rad。"""
import math
from robotics_demo import rotate2d


def optical_to_link(point_optical):
    """理想共原点安装：光学 X右Y下Z前 → link X前Y左Z上。"""
    optical_x, optical_y, optical_z = point_optical
    return optical_z, -optical_x, -optical_y


def aim_angles(point_reference):
    """输入固定瞄准参考系中的三维点，返回 (yaw, elevation)，均为 rad。

    参考系 X前Y左Z上，理想转轴共点。elevation 向上为正。
    如果输入有非有限值，或水平距离 <= 1e-12 m，应抛出 ValueError。
    """
    x, y, z = point_reference
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError("目标坐标必须是有限数值")
    horizontal_distance = math.hypot(x, y)
    if horizontal_distance <= 1e-12:
        raise ValueError("目标水平距离过小，yaw 没有唯一解")
    return math.atan2(y, x), math.atan2(z, horizontal_distance)


def small_yaw_to_base(point_small, big_yaw, small_yaw, small_offset, big_offset):
    """将小 yaw 中的三维点换到底盘中，返回 (x, y, z)。

    两根 yaw 轴均竖直，角度均为相对父坐标系的角度，向左为正。
    small_offset：小 yaw 原点在大 yaw 平台 L 中的位置，用 L 的轴表达。
    big_offset：大 yaw 原点在底盘 B 中的位置，用 B 的轴表达。
    p_L = Rz(small_yaw) p_S + small_offset
    p_B = Rz(big_yaw) p_L + big_offset
    """
    # S → L：small_offset 已经用 L 的轴表达，在旋转目标后加入。
    large_x, large_y = rotate2d(point_small[0], point_small[1], small_yaw)
    large_x += small_offset[0]
    large_y += small_offset[1]
    large_z = point_small[2] + small_offset[2]

    # L → B：大 yaw 同时旋转目标位移和小 yaw 的安装偏移。
    base_x, base_y = rotate2d(large_x, large_y, big_yaw)
    return base_x + big_offset[0], base_y + big_offset[1], large_z + big_offset[2]
