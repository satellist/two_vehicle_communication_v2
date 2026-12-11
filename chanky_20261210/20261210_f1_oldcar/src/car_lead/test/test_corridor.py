"""路徑走廊（雷達防撞）的幾何測試。python3 -m pytest -q test   （不需要 ROS）

座標：base_link，x 往前、y 往左。車身（預設）：base_link 往前 0.43、往後 0.09、寬 0.27，走廊邊界餘裕 0.08。
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from car_lead.corridor import (CorridorGuard, Path, corridor_check, future_poses, kth_smallest,  # noqa: E402
                               scan_points)

FRONT, REAR, WIDTH, MARGIN = 0.43, 0.09, 0.27, 0.08
HW = WIDTH / 2


def guard(**kw):
    return CorridorGuard(front=FRONT, rear=REAR, width=WIDTH, margin=MARGIN, **kw)


def straight_path():
    """從原點往 +x 的長直線（封閉成大長方形，另一邊很遠）。"""
    xs = np.arange(-5.0, 5.0, 0.02)
    top = np.stack([xs, np.zeros_like(xs)], axis=1)
    bottom = np.stack([xs[::-1], np.full_like(xs, 20.0)], axis=1)
    return Path(np.vstack([top, bottom])), 5.0           # 原點在 s = 5.0


def circle_path(radius, left=True):
    """從原點、朝 +x 出發的圓：left = 往左彎（逆時針），否則往右彎。"""
    n = int(2 * math.pi * radius / 0.02)
    a = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    sign = 1.0 if left else -1.0
    xy = np.stack([radius * np.sin(a), sign * radius * (1.0 - np.cos(a))], axis=1)
    return Path(xy), 0.0


def blob(x, y, n=5, spread=0.02):
    """一小團點（模擬雷達打到一個物體的幾個點）。"""
    return np.array([(x, y + spread * (k - n // 2) / max(1, n // 2)) for k in range(n)])


def car_points(cx, cy, yaw, length=0.51, width=0.27, step=0.01):
    """一台車（矩形）四個邊上的點。"""
    hl, hw = length / 2, width / 2
    corners = [(hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw)]
    pts = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        n = max(2, int(math.hypot(bx - ax, by - ay) / step))
        for t in np.linspace(0, 1, n, endpoint=False):
            lx, ly = ax + t * (bx - ax), ay + t * (by - ay)
            pts.append((cx + lx * math.cos(yaw) - ly * math.sin(yaw), cy + lx * math.sin(yaw) + ly * math.cos(yaw)))
    return np.array(pts)


def u_obs(points, path, s, stop_u=0.25, **kw):
    return guard().evaluate(points, path, s, kw.get('d', 0.0), kw.get('heading_err', 0.0), stop_u)[0]


# ---------------- 路線取樣 ----------------
def test_future_poses_start_at_origin_and_converge():
    path, s = straight_path()
    u, poses = future_poses(path, s, 0.06, math.radians(5), 1.0)
    assert np.allclose(poses[0], 0.0)
    # 現在在路線左邊 6 cm、車頭偏左 5°：0.5 m 後回到路線上（base_link 座標裡往右回來）
    k = int(np.argmin(abs(u - 0.6)))
    world_y = 0.0   # 路線在世界座標 y = 0；把 poses 換回世界座標檢查
    c, sn = math.cos(math.radians(5)), math.sin(math.radians(5))
    wy = 0.06 + sn * poses[k, 0] + c * poses[k, 1]
    assert abs(wy - world_y) < 1e-6


def test_scan_points_with_laser_offset():
    pts = scan_points([1.0, float('inf'), float('nan'), 0.01, 2.0], -math.pi / 2, math.pi / 4,
                      range_min=0.02, laser=(0.11, 0.0, 0.0))
    assert pts.shape == (2, 2)                                  # inf、nan、比 range_min 近的都丟掉
    assert np.allclose(pts[0], (0.11, -1.0), atol=1e-9)        # -90°：右邊
    assert np.allclose(pts[1], (0.11, 2.0), atol=1e-9)         # +90°：左邊
    # 雷達裝歪（yaw）：0° 的光束在車身座標轉了 0.1 rad
    pts = scan_points([1.0], 0.0, 0.1, laser=(0.11, 0.02, 0.1))
    assert np.allclose(pts[0], (0.11 + math.cos(0.1), 0.02 + math.sin(0.1)), atol=1e-9)


# ---------------- 直線 ----------------
def test_straight_obstacle_on_path_triggers():
    path, s = straight_path()
    u = u_obs(blob(FRONT + 0.20, 0.0), path, s)
    assert abs(u - (0.20 - MARGIN)) < 0.021                 # 車頭前方 0.2 m：再前進 0.2 - 餘裕 走廊邊界就碰到
    assert u <= 0.25


def test_straight_obstacle_far_ahead_not_within_stop():
    path, s = straight_path()
    u = u_obs(blob(FRONT + 1.0, 0.0), path, s)
    assert u > 0.25                                         # 看得到（顯示用），但還不用停


def test_straight_side_wall_not_in_corridor():
    path, s = straight_path()
    # 離車身 0.12 m 的牆（並排路段前車路線離牆最近約這麼多）
    wall = np.array([(x, HW + 0.12) for x in np.arange(-0.5, 2.0, 0.01)])
    assert math.isinf(u_obs(wall, path, s))


def test_corner_of_obstacle_grazing_path_triggers():
    path, s = straight_path()
    # 斜停在前方旁邊的車：車角伸進走廊 3 cm（照路線開過去會擦到）
    pts = car_points(FRONT + 0.35, HW + 0.135 + 0.05, math.radians(30))
    assert u_obs(pts, path, s, stop_u=0.3) <= 0.3


# ---------------- 左彎 / 右彎 ----------------
def test_left_curve_obstacle_on_path_triggers_but_not_straight_ahead():
    path, s = circle_path(1.0, left=True)
    # 路線上 0.65 m 處（不在正前方，偏左）的障礙：要停
    x, y, _ = path.at(s + 0.65)
    assert u_obs(blob(float(x), float(y)), path, s, stop_u=0.3) <= 0.3
    # 正前方但在彎道外側（路線往左彎走了）：例如彎道外側的牆，不管
    assert math.isinf(u_obs(blob(0.75, -0.12), path, s, stop_u=0.3))


def test_right_curve_obstacle_on_path_triggers_but_not_straight_ahead():
    path, s = circle_path(1.0, left=False)
    x, y, _ = path.at(s + 0.65)
    assert u_obs(blob(float(x), float(y)), path, s, stop_u=0.3) <= 0.3
    assert math.isinf(u_obs(blob(0.75, 0.12), path, s, stop_u=0.3))


def test_curve_walls_not_in_corridor():
    for left in (True, False):
        path, s = circle_path(1.0, left=left)
        sign = 1.0 if left else -1.0
        center = np.array([0.0, sign * 1.0])
        a = np.linspace(-0.3, 1.2, 300)
        # 車身離牆 0.11 m（比餘裕 0.08 大）：內側的牆最靠近車身側面中段（半徑 R - 半寬），
        # 外側的牆最靠近往外甩的車頭外角（半徑 sqrt(FRONT² + (R + 半寬)²)）
        for r in (1.0 - HW - 0.11, math.hypot(FRONT, 1.0 + HW) + 0.11):
            wall = np.stack([center[0] + r * np.sin(a), center[1] - sign * r * np.cos(a)], axis=1)
            assert math.isinf(u_obs(wall, path, s, stop_u=0.3)), (left, r)


# ---------------- 另一台車 ----------------
def test_side_by_side_car_does_not_trigger():
    path, s = straight_path()
    for dx in (-0.4, 0.0, 0.3, 0.6):                         # 在旁邊、稍微超前、超前半個車身
        for gap in (0.12, 0.25):                             # 正常超車時兩車車身之間 0.12 ~ 0.25 m
            pts = car_points(0.17 + dx, HW + gap + 0.135, 0.0)
            assert math.isinf(u_obs(pts, path, s, stop_u=0.3)), (dx, gap)


def test_side_by_side_car_in_curve_does_not_trigger():
    for left in (True, False):
        R = 1.2
        path, s = circle_path(R, left=left)
        sign = 1.0 if left else -1.0
        for ds in (0.0, 0.4):
            x, y, th = path.at(s + 0.17 + ds)
            # 在外側並排（車身之間 0.12 m）。彎道裡前車的車頭外角會往外甩到 sqrt(FRONT² + (R + 半寬)²)，
            # 車身之間的距離要從那裡算
            off = -sign * (math.hypot(FRONT, R + HW) - R + 0.12 + 0.135)
            cx, cy = float(x) - off * math.sin(th), float(y) + off * math.cos(th)
            pts = car_points(cx, cy, float(th))
            assert math.isinf(u_obs(pts, path, s, stop_u=0.3)), (left, ds)


def test_car_on_path_ahead_triggers():
    path, s = straight_path()
    pts = car_points(FRONT + 0.15 + 0.255, 0.0, 0.0)          # 停在路線上，車尾離前車車頭 0.15 m
    assert abs(u_obs(pts, path, s) - (0.15 - MARGIN)) < 0.021


def test_car_cutting_in_far_ahead_does_not_trigger_stop():
    path, s = straight_path()
    pts = car_points(FRONT + 0.5 + 0.255, 0.05, math.radians(-10))   # 超過去後在前方切回來（車尾離車頭約 0.5 m）
    assert u_obs(pts, path, s, stop_u=0.25) > 0.25


# ---------------- 雜點 / 連續確認 / 自己的車殼 ----------------
def test_single_noise_point_does_not_trigger():
    path, s = straight_path()
    assert math.isinf(u_obs(np.array([(FRONT + 0.1, 0.0)]), path, s))
    assert math.isinf(u_obs(np.array([(FRONT + 0.1, 0.0), (FRONT + 0.12, 0.01)]), path, s))
    assert u_obs(np.array([(FRONT + 0.1, 0.0), (FRONT + 0.12, 0.01), (FRONT + 0.11, -0.01)]), path, s) < 0.25


def test_points_inside_own_body_ignored():
    path, s = straight_path()
    own = np.array([(0.2, 0.0), (0.25, 0.05), (0.3, -0.05), (0.0, 0.1)])    # 雷達打到自己的車殼 / 線材
    assert math.isinf(u_obs(own, path, s))


def test_confirm_consecutive_scans():
    g = guard(confirm=2)
    assert not g.update(0.1, 0.25)
    assert g.update(0.1, 0.25)
    assert not g.update(1.0, 0.25)                           # 中斷就重新數
    assert not g.update(0.1, 0.25)
    assert g.update(0.0, 0.25)


def test_kth_smallest_and_empty():
    assert kth_smallest([], 3) == float('inf')
    assert kth_smallest([0.3, float('inf'), 0.1, 0.2], 3) == 0.3
    first, clear = corridor_check(np.zeros((0, 2)), np.array([0.0]), np.zeros((1, 3)), FRONT, REAR, WIDTH, MARGIN)
    assert len(first) == 0 and len(clear) == 0


def test_no_path_falls_back_to_straight():
    g = guard()
    assert g.evaluate(blob(FRONT + 0.1, 0.0), None, None, stop_u=0.25)[0] < 0.25
    assert math.isinf(g.evaluate(blob(FRONT + 0.1, HW + 0.12), None, None, stop_u=0.25)[0])


def test_hold_while_stopped_uses_wider_margin():
    g = guard(confirm=2)
    # 停著的時候障礙在走廊邊界附近抖（定位雜訊）：clear 在 margin ~ margin + hold_extra 之間 -> 繼續停
    assert g.update(float('inf'), 0.25, clear=MARGIN + 0.02, holding=True)
    assert g.update(float('inf'), 0.25, clear=MARGIN + g.hold_extra, holding=True)
    # 真的離開了 -> 不再擋
    assert not g.update(float('inf'), 0.25, clear=MARGIN + g.hold_extra + 0.01, holding=True)
    # 沒有停著（holding = False）時不用比較寬的條件
    assert not g.update(float('inf'), 0.25, clear=MARGIN + 0.02, holding=False)
