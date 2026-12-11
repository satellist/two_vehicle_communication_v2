"""前車雷達防撞：沿「自己接下來要走的路線」的走廊檢查。純幾何，不依賴 ROS，可以直接單元測試。

舊的做法是固定的正前方扇形（±12°）。前車沿固定路線繞圈、在彎道 / 並排路段時，真正會撞到的東西
不一定在正前方（例如停在斜前方、路線擦過去的車），而正前方扇形在彎道裡又會掃到外側的牆。
這裡改成：

  1. 從路線（Pure Pursuit 正在追的那條 waypoints）取出前車接下來 u = 0 ~ horizon 公尺的
     base_link 位姿。目前的橫向偏移 / 車頭方向差在 blend 公尺內線性收斂回路線（Pure Pursuit 的行為）。
  2. 每個位姿放一個車身矩形（base_link 往前 front、往後 rear、寬 width），
     雷達點到這些矩形的距離 <= margin，就算「在走廊內」；記下最早在哪個 u 碰到。
  3. 換算成「從雷達量起、沿路線的距離」= u + （車頭到雷達的距離），跟舊的 front_stop_dist 同一個量尺。

走廊外的東西（並排的車、彎道的牆）不管；目前車身裡面的點（雷達打到自己的車殼）也不管。
"""
import math

import numpy as np


class Path:
    """封閉路線（N×2，map 座標），可以用沿線距離 s 取位置和切線方向。"""

    def __init__(self, xy):
        xy = np.asarray(xy, dtype=float)[:, :2]
        if len(xy) >= 2 and np.hypot(*(xy[0] - xy[-1])) < 1e-6:
            xy = xy[:-1]
        if len(xy) < 3:
            raise ValueError('路線點數太少')
        self.p0 = xy
        self.seg = np.roll(xy, -1, axis=0) - xy
        self.seg_len = np.maximum(np.hypot(self.seg[:, 0], self.seg[:, 1]), 1e-9)
        self.s0 = np.concatenate([[0.0], np.cumsum(self.seg_len)[:-1]])
        self.length = float(self.seg_len.sum())
        self.heading = np.arctan2(self.seg[:, 1], self.seg[:, 0])

    def at(self, s):
        """沿線距離 s（可以是陣列，會自動繞圈）-> (x, y, 切線方向)。"""
        s = np.mod(np.asarray(s, dtype=float), self.length)
        i = np.clip(np.searchsorted(self.s0, s, side='right') - 1, 0, len(self.p0) - 1)
        t = (s - self.s0[i]) / self.seg_len[i]
        x = self.p0[i, 0] + t * self.seg[i, 0]
        y = self.p0[i, 1] + t * self.seg[i, 1]
        return x, y, self.heading[i]


def future_poses(path, s, d, heading_err, horizon, step=0.02, blend=0.5):
    """前車接下來的 base_link 位姿，用「現在的 base_link」當座標原點（x 往前、y 往左）。

    s, d：目前在路線上的沿線距離、橫向偏移（左正）；heading_err：車頭方向 - 路線切線方向（rad）。
    回傳 (u, poses)：u（K,）沿線前進量，poses（K, 3）= (x, y, yaw)；poses[0] 永遠是 (0, 0, 0)。
    """
    u = np.arange(0.0, max(horizon, 0.0) + 1e-9, step)
    if u[-1] < horizon - 1e-9:
        u = np.append(u, horizon)
    x, y, th = path.at(s + u)
    w = np.clip(1.0 - u / max(blend, 1e-6), 0.0, 1.0)       # 偏移 / 方向差逐漸收斂回路線
    nx, ny = -np.sin(th), np.cos(th)
    x = x + d * w * nx
    y = y + d * w * ny
    yaw = th + heading_err * w
    # 換到現在的 base_link 座標
    x0, y0, yaw0 = x[0], y[0], yaw[0]
    c, sn = math.cos(yaw0), math.sin(yaw0)
    dx, dy = x - x0, y - y0
    bx = c * dx + sn * dy
    by = -sn * dx + c * dy
    byaw = (yaw - yaw0 + np.pi) % (2 * np.pi) - np.pi
    return u, np.stack([bx, by, byaw], axis=1)


def straight_poses(horizon, step=0.02):
    """沒有路線時：假設直直往前（舊扇形的近似）。"""
    u = np.arange(0.0, max(horizon, 0.0) + 1e-9, step)
    return u, np.stack([u, np.zeros_like(u), np.zeros_like(u)], axis=1)


def scan_points(ranges, angle_min, angle_increment, range_min=0.02, range_max=float('inf'),
                laser=(0.0, 0.0, 0.0)):
    """LaserScan -> base_link 座標的點（P×2）。laser = 雷達在 base_link 的 (x, y, yaw)。"""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r)) + laser[2]
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    r, a = r[ok], a[ok]
    return np.stack([laser[0] + r * np.cos(a), laser[1] + r * np.sin(a)], axis=1)


def corridor_check(points, u, poses, front, rear, width, margin, clear_upto=None):
    """每個點：被走廊（車身矩形 + margin）蓋到時的最小前進量 u_hit（沒碰到 = inf），
    以及到走廊（前進量 <= clear_upto 的那一段車身矩形；None = 全部）的最小距離 clear。

    points（P×2，base_link 座標）。在「現在的車身」裡面的點（雷達打到自己的車殼 / 線材）一律忽略。
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    u = np.asarray(u, dtype=float)
    hw = 0.5 * width
    if len(pts):
        inside_now = (pts[:, 0] >= -rear) & (pts[:, 0] <= front) & (np.abs(pts[:, 1]) <= hw)
        # 太遠的點不可能碰到走廊：先濾掉（省計算）
        reach = float(np.hypot(poses[:, 0], poses[:, 1]).max()) + math.hypot(max(front, rear), hw) + margin + 0.5
        pts = pts[~inside_now & (np.hypot(pts[:, 0], pts[:, 1]) <= reach)]
    if len(pts) == 0:
        return np.full(0, np.inf), np.full(0, np.inf)
    px, py = pts[:, 0][None, :], pts[:, 1][None, :]
    cx, cy, cyaw = poses[:, 0][:, None], poses[:, 1][:, None], poses[:, 2][:, None]
    c, s = np.cos(cyaw), np.sin(cyaw)
    qx = c * (px - cx) + s * (py - cy)
    qy = -s * (px - cx) + c * (py - cy)
    ex = np.maximum(np.maximum(-rear - qx, qx - front), 0.0)
    ey = np.maximum(np.abs(qy) - hw, 0.0)
    dist = np.hypot(ex, ey)                       # K×P：點到每個位姿車身的距離
    near = u <= (np.inf if clear_upto is None else clear_upto + 1e-9)
    clear = dist[near].min(axis=0) if near.any() else np.full(dist.shape[1], np.inf)
    hit = dist <= margin
    first = np.where(hit.any(axis=0), u[np.argmax(hit, axis=0)], np.inf)
    return first, clear


def kth_smallest(values, k):
    """第 k 小（k 從 1 起算）；不夠 k 個有限值回傳 inf。單一雜點不會觸發（k >= 2）。"""
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if len(v) < max(1, k):
        return float('inf')
    return float(np.partition(v, k - 1)[k - 1])


class CorridorGuard:
    """把走廊判定包成「每一筆雷達呼叫一次」的狀態機：要連續 confirm 筆都在停車距離內才算有障礙。

    停下來之後（holding）改用比較寬的條件（邊界餘裕 + hold_extra、不用連續確認）判斷障礙還在不在：
    定位雜訊會讓走廊左右抖 2~3 cm，剛好在邊界上的障礙會時有時無，不加寬的話會「淨空 -> 走一點 -> 又停」一路蹭過去。
    """

    def __init__(self, front=0.43, rear=0.09, width=0.27, margin=0.08, min_points=3, confirm=2,
                 step=0.02, blend=0.5, view=1.5, hold_extra=0.04):
        self.front, self.rear, self.width, self.margin = front, rear, width, margin
        self.hold_extra = hold_extra
        self.min_points, self.confirm = int(min_points), int(confirm)
        self.step, self.blend, self.view = step, blend, view
        self.count = 0

    def evaluate(self, points, path=None, s=None, d=0.0, heading_err=0.0, stop_u=0.15):
        """回傳 (u_obs, clear)：

        u_obs：走廊裡（往前 view 公尺內）第 min_points 近的障礙在前進多少公尺時會碰到（inf = 沒有）
        clear：停車距離（前進 stop_u）內，走廊到最近障礙（第 min_points 近）的距離，只用於顯示 / 分析
        """
        horizon = max(stop_u, self.view)
        if path is not None and s is not None:
            u, poses = future_poses(path, s, d or 0.0, heading_err or 0.0, horizon, self.step, self.blend)
        else:
            u, poses = straight_poses(horizon, self.step)
        first, clear = corridor_check(points, u, poses, self.front, self.rear, self.width, self.margin,
                                      clear_upto=stop_u)
        return kth_smallest(first, self.min_points), kth_smallest(clear, self.min_points)

    def update(self, u_obs, stop_u, clear=float('inf'), holding=False):
        """這一筆雷達的 u_obs 在停車距離內 -> 累計；回傳是否要停（已經連續 confirm 筆，
        或 holding = 已經因為障礙停著、而障礙離走廊還在 margin + hold_extra 以內）。"""
        self.count = self.count + 1 if u_obs <= stop_u else 0
        if holding and clear <= self.margin + self.hold_extra:
            return True
        return self.count >= max(1, self.confirm)
