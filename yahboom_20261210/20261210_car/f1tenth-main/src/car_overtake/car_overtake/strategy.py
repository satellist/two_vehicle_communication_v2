"""超車策略（車道版）：純邏輯，不依賴 ROS，可以直接單元測試。

前提（使用者的要求）：前車不讓路。前車沿固定的路線等速繞圈，不因為後車做任何反應；
超車完全由後車自己完成。

為什麼不用原版 OvertakingSelector（overtaking_ros2 + 五條候選路徑）：
    閉迴路模擬（專案根目錄 sim/）重現了實車「超車超到一半就停住」的現象，原因有四個：
    1. 參考線有一段曲率（1.59 1/m）超過候選路徑的曲率上限（1.353 1/m = 這台車的最小迴轉半徑）。
       只要前方 2 m 內包含這一段，3 號候選（中心線）就被判定 smoothness_limit，
       於是「巡航 / 跟車 / 退回」全部不能選，只剩 STOP：yield，而且之後每一輪都一樣，車子永遠停住。
    2. 超車中（self.side 有值）只要還沒超過前車，就不會產生「回中心線」的路徑；
       車子離中心線超過 0.25 m 時 3 號候選又無效，所以超不過去時沒有退路。
    3. 候選路徑的橫向目標是「前方 2 m 處可行駛範圍的中點 / 邊緣」，跟前車在哪裡無關，
       賽道一變窄目標就跳動，車子被帶到最外側貼牆，然後所有候選都被靜態檢查拒絕。
    4. 圈數差用「未取餘數」的 gap：超過一次之後 gap 變成 -8 m 之類，第二次追上前車時
       跟車速度算出來是 0，車子直接停在前車後面。

地圖是當天現場搭的，寬窄、形狀每次都不同（教室繞島一圈的那幾張都很窄：前車走在參考線正中間時沒有任何一段夠寬可以並排）。
所以前車的「固定路線」在可以並排的路段靠向一側（refline.py 匯出、隨地圖包傳給前車；見 LaneMap.lead_line），
把另一側留出來當超車道。這條路線是固定的，前車每一圈都這樣走，不是看到後車才讓。
哪裡可以並排、靠哪一側、前車多快時後車要多快，全部從當天的地圖資產算出來（沒有針對某一張地圖的設定）；
筆電上可以用 sim/mapcheck.py 先檢查，車上啟動時 log 也會印出同樣的速度表和建議。

這裡的做法：
    - LaneMap：沿參考線建立「左 / 右兩側還有多少橫向空間」的表（來自地圖資產的安全域）。
      車道寬度的變化限制在車子換道跟得上的範圍內（reachable），轉折處磨圓。
    - 超車道 = 前車路線往外 need 公尺（並排時兩車中心的橫向距離），但不超出可用空間。
    - 每一條路徑仍然用原版的單軌模型 rollout 檢查「牆」和「前車」（SingleTrackRollout），
      從快到慢找出第一個安全的速度；都不安全才停車。
    - 回參考線的路徑永遠存在（不受曲率上限、0.25 m 限制），所以超不過去時可以退回前車後面，
      停在任何位置也能重新起步。
    - 開始超車前先做「整段預演」（preview）：前車照它的路線等速前進，後車沿超車道加速，
      往前推算能不能在超車道變窄之前完全超過。不行就繼續跟車，等前車走到可以超的位置。
    - 換道路徑固定在「開始換道的那一點」（anchor），不是每 0.1 秒從車子目前的位置重畫：
      這樣車子實際走的橫向軌跡跟預演算的是同一條，Pure Pursuit 也不會因為路徑一直重畫而越收越慢。
"""
import math

import numpy as np

SPEED_STEPS = (1.0, 0.75, 0.5, 0.3)      # 巡航速度的幾成，從快到慢試
SHIFT_KAPPA = 1.2                        # 換道時橫向位置對賽道進度的二次微分上限 1/m
#                                          （三次曲線橫移 x 公尺要用 sqrt(6 x / SHIFT_KAPPA) 公尺的路）
PATH_BEHIND = 0.25                       # 路徑從車身中心後方這麼遠開始（Pure Pursuit 的追蹤點是後輪軸）
# 餘裕怎麼分：並排的寬度是固定的，留給「兩車之間」多一點，留給「後車離牆」就少一點。
# 模擬掃過各種速度組合：兩車之間 0.15、離安全域邊界 0.08 時，後車拉出去那一段離牆最近只剩 2.5 cm（兩車之間卻有 0.27 m）；
# 改成 0.12 / 0.10 之後離牆最近 7.5 cm（多數 9 ~ 12 cm）、兩車之間最近 0.18 m，超車次數不變。
PAIR_CLEARANCE = 0.12                    # m，兩車車身之間保留的距離（launch 的 pair_clearance 預設值）
LANE_INSET = 0.10                        # m，車道離安全域邊界再往內縮多少（決策節點的 lane_inset 預設值）


def wrap_gap(gap, length):
    """把圈數差折回 (-L/2, L/2]：前車在前方為正。"""
    return (gap + length / 2.0) % length - length / 2.0


def blend_length(delta):
    """橫移 delta（m）要用多長的路（m）。0.5 m -> 1.6 m；小於 0.13 m 一律 0.8 m。"""
    return float(np.clip(math.sqrt(6.0 * abs(delta) / SHIFT_KAPPA), 0.8, 2.4))


def reachable(room, ds, lag=0.0, kappa=1.0):
    """環狀陣列的下包絡：車道寬度的變化要是車子換道跟得上的。

    離窄處 r 公尺的地方，最多只能比窄處寬 kappa r² / 4：橫向「先加速再減速」各一半（二次微分 ±kappa），
    走 r 公尺剛好橫移這麼多、而且到位時不再往外移。
    固定斜率的包絡（每公尺 0.6 m）在窄道前太樂觀：車子來不及收回來，會被帶到牆邊、所有路徑都不安全而停住。
    lag：車子實際的橫向位置落後路徑這麼多公尺，所以前方變窄要提早這麼多開始收。
    """
    room = np.array(room, float)
    n = len(room)
    for k in range(1, int(round(lag / ds)) + 1):
        room = np.minimum(room, np.roll(room, -k))
    out = room.copy()
    reach = math.sqrt(4.0 * max(float(room.max()), 1e-6) / kappa)
    for k in range(1, min(n // 2, int(reach / ds) + 1) + 1):
        extra = kappa * (k * ds) ** 2 / 4.0
        out = np.minimum(out, np.minimum(np.roll(room, k), np.roll(room, -k)) + extra)
    return out


def pair_geometry(ego_length, ego_width, lead_length, lead_width, pair_clearance, lane_buffer=0.06):
    """兩台車並排的幾何：回傳 (sep, span, need)。

    車身用三個圓盤表示（跟 rollout 一樣）：圓盤半徑 = hypot(length / 6, width / 2)，前後圓盤中心離車身中心 length / 3。
    sep：並排時兩車「圓盤中心」至少相距多遠（兩個圓盤半徑 + 間距 + 0.04，跟 rollout 的判定一致）；
    span：兩車車身中心沿賽道相距這麼遠以內，最前 / 最後的圓盤就會並排；
    need：超車道離前車路線的橫向距離（sep 再多留 lane_buffer）。
    """
    radius = lambda length, width: math.hypot(length / 6.0, width / 2.0)   # noqa: E731
    sep = radius(ego_length, ego_width) + radius(lead_length, lead_width) + pair_clearance + 0.04
    return sep, ego_length / 3.0 + lead_length / 3.0, sep + lane_buffer


def speed_advice(table, pass_max):
    """速度可行性表 [(前車車速, 後車超車至少要多快 / None = 再快也超不過), ...] -> 給現場的人看的建議。

    lead_max：從最慢的開始「連續都超得過」（需要的速度 <= pass_max）的最高前車車速；None = 用現在的上限都超不過。
    recommend：建議的前車車速 = lead_max 的前一級（留一點餘裕；最慢那一級就是上限時只能用它）。
    first_fail：lead_max 之後第一個超不過的前車車速。reason：超不過的原因。lines：要印出來的文字。
    """
    table = sorted(table)
    ok = [need is not None and need <= pass_max + 1e-6 for _, need in table]
    k = 0
    while k < len(table) and ok[k]:
        k += 1
    lead_max = table[k - 1][0] if k else None
    recommend = None if not k else table[max(0, k - 2)][0]
    first_fail = table[k][0] if k < len(table) else None
    lines, reason = [], ''
    if lead_max is None:
        if not table:
            reason = '沒有可以並排的路段'
        elif table[0][1] is None:
            reason = f'可並排的路段太短：前車 {table[0][0]:.2f} m/s 也超不過'
        else:
            reason = (f'前車 {table[0][0]:.2f} m/s 時後車上限至少要 {table[0][1]:.1f} m/s，現在只有 {pass_max:.1f}'
                      f'（max_speed 調到 {table[0][1]:.1f} 以上才超得過）')
        lines.append(f'⚠ 用現在的設定這張地圖不會超車：{reason} → 只會跟車（不會硬超）')
    else:
        lines.append(f'建議：前車 cruise_speed 用 {recommend:.2f} m/s（最多 {lead_max:.2f}），後車 max_speed {pass_max:.1f} m/s')
        if first_fail is not None:
            need = table[k][1]
            more = '再快也超不過' if need is None else f'要讓前車跑 {first_fail:.2f}，後車上限至少要 {need:.1f} m/s'
            lines.append(f'  前車 {first_fail:.2f} m/s 以上就只會跟車（{more}）')
    return dict(lead_max=lead_max, recommend=recommend, first_fail=first_fail, reason=reason, lines=lines)


class LaneMap:
    """沿參考線每 ds 一格：曲率、左右兩側可以讓「車身中心」偏移多遠。

    sample(s 陣列) -> (xy, 切線, 方向角, 曲率)；lower / upper 是地圖資產安全域每一列（row_step）的
    橫向範圍（已經扣掉車寬一半 + 安全邊界），這裡再往內縮 inset。
    kappa_max：可用空間（room）用的曲率上限 1/m。前車的固定路線（lead_line）也用 room 算，
    要跟匯出前車路線的 refline.py 一樣，所以這個值不要跟著轉向模型改。
    steer_kappa：(左轉, 右轉) 車子實際轉得過去的曲率上限（None = 兩邊都是 kappa_max）。
    舵機中位 trim 不在正中間時左右的最大轉角不一樣（見 steering.SteerMap）；只用在 feasible() / 換道長度。
    """

    def __init__(self, sample, length, lower, upper, row_step, *, ds=0.02, inset=LANE_INSET, lag=0.1,
                 kappa_max=1.2, steer_kappa=None):
        self.sample = sample
        self.L = float(length)
        n = max(16, int(round(self.L / ds)))
        self.n, self.ds = n, self.L / n
        self.s = np.arange(n) * self.ds
        self.kappa = np.asarray(sample(self.s)[3], float)
        lower, upper = np.asarray(lower, float), np.asarray(upper, float)
        rows = len(lower)
        half = int(math.ceil(self.ds / 2.0 / row_step))
        index = (np.floor(self.s / row_step).astype(int)[:, None] + np.arange(-half, half + 1)[None, :]) % rows
        lo = np.where(np.isfinite(lower), lower, 0.0)[index].max(axis=1)
        hi = np.where(np.isfinite(upper), upper, 0.0)[index].min(axis=1)
        self.inset = float(inset)
        self.raw = {1: np.clip(hi - inset, 0.0, None), -1: np.clip(-lo - inset, 0.0, None)}
        # 彎道內側：偏移 d 的路徑曲率 = kappa / (1 - kappa d)，不能超過車子轉得過去的曲率 kappa_max
        self.kappa_max = float(kappa_max)
        self.steer_kappa = (self.kappa_max, self.kappa_max) if steer_kappa is None else \
            (float(steer_kappa[0]), float(steer_kappa[1]))
        inner = self.inner_limit(self.kappa_max, self.kappa_max)
        for side in (1, -1):
            inside = side * self.kappa > 0
            self.raw[side] = np.where(inside, np.minimum(self.raw[side], inner), self.raw[side])
        self.room = {side: reachable(r, self.ds, lag) for side, r in self.raw.items()}

    def _at(self, table, s):
        return np.interp(np.mod(s, self.L), self.s, table, period=self.L)

    def inner_limit(self, left, right):
        """彎道內側最多能偏多遠：偏移 d 的路徑曲率 kappa / (1 - |kappa| d) 不超過上限（左彎 left、右彎 right）。"""
        k = np.abs(self.kappa)
        limit = np.where(self.kappa > 0, left, right)
        return np.where(k >= limit, 0.0, (1.0 - k / limit) / np.maximum(k, 1e-6))

    def curvature(self, d, width=0.15):
        """離參考線 d（每格一個值）的那條路徑的曲率（有正負號，左轉為正），前後 width 公尺平均。"""
        if not hasattr(self, '_frame'):
            ref, tangent = self.sample(self.s)[:2]
            self._frame = (np.asarray(ref, float), np.column_stack((-tangent[:, 1], tangent[:, 0])))
        ref, normal = self._frame
        xy = ref + np.asarray(d, float)[:, None] * normal
        step = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
        heading = np.arctan2(step[:, 1], step[:, 0])
        turn = (np.roll(heading, -1) - np.roll(heading, 1) + math.pi) % (2.0 * math.pi) - math.pi
        kappa = turn / np.maximum(np.hypot(step[:, 0], step[:, 1]), 1e-6)
        w = max(1, int(round(width / self.ds)))
        return np.convolve(np.r_[kappa[-w:], kappa, kappa[:w]], np.ones(2 * w + 1) / (2 * w + 1), 'valid')

    def feasible(self, side, table, width=0.2, iterations=80, tolerance=0.02):
        """把 side 那一側的車道（每格離參考線多遠，正值）修成車子轉得過去的形狀。

        車道在彎道裡往內收（或往外拉）時，橫向位置的二次微分直接加在曲率上：參考線本身已經轉得很急的地方，
        再往內收一點，路徑曲率就超過車子的極限（steer_kappa，左右分開），車子追不上、往外偏向牆。
        做法：彎道內側先限制在 inner_limit(steer_kappa) 以內；曲率超過極限（而且比參考線本身超過得多）的地方，
        把車道跟前後 width 公尺平均（往內收的轉折變緩，往外拉的轉折也變緩），不超出可用空間；
        重複到沒有超過或 iterations 次。參考線本身就超過極限的地方修不了（那是賽道的問題），只要求不要比參考線更糟。
        """
        left, right = self.steer_kappa
        room = self.room[side]
        if (left, right) != (self.kappa_max, self.kappa_max):
            room = np.minimum(room, np.where(side * self.kappa > 0, self.inner_limit(left, right), np.inf))
        d = np.minimum(np.asarray(table, float), room)
        base = self.curvature(np.zeros(self.n))
        allowed = np.maximum(base - left, 0.0) + np.maximum(-right - base, 0.0) + tolerance
        w = max(1, int(round(width / self.ds)))
        kernel = np.ones(2 * w + 1) / (2 * w + 1)
        for _ in range(iterations):
            kappa = self.curvature(side * d)
            bad = np.maximum(kappa - left, 0.0) + np.maximum(-right - kappa, 0.0) > allowed
            if not bad.any():
                break
            near = np.convolve(np.r_[bad[-w:], bad, bad[:w]].astype(float), np.ones(2 * w + 1), 'valid') > 0
            mean = np.convolve(np.r_[d[-w:], d, d[:w]], kernel, 'valid')
            d = np.where(near, np.clip(mean, 0.0, room), d)
        return d

    def room_at(self, side, s):
        return self._at(self.room[side], s)

    def kappa_at(self, s):
        return self._at(self.kappa, s)

    def ahead(self, s, s0):
        """s 在 s0 前方幾公尺（環狀，折回 (-L/2, L/2]）。"""
        return np.mod(np.asarray(s, float) - s0 + self.L / 2.0, self.L) - self.L / 2.0

    def runs(self, mask):
        """環狀布林陣列裡連續為 True 的區段：[格子編號陣列, ...]。"""
        if not mask.any():
            return []
        if mask.all():
            return [np.arange(self.n)]
        start = int(np.flatnonzero(~mask)[0])
        z = np.roll(mask, -start)
        edges = np.flatnonzero(np.diff(np.r_[False, z, False].astype(int)))
        return [(np.arange(a, b) + start) % self.n for a, b in zip(edges[::2], edges[1::2])]

    def pass_runs(self, side, line, need, min_zone=0.8):
        """後車可以在前車 side 那一側並排的路段：[格子編號陣列, ...]（LaneSelector 的 zones 和前車路線用同一個判定）。

        超車道離前車路線 need（至少 0.25 m）、這一側的可用空間夠（容許差 3 cm），連續 min_zone 公尺以上。
        整圈都夠寬時回傳整圈（一個路段）。
        """
        wide = self.room[side] >= np.maximum(0.25, side * np.asarray(line, float) + need) - 0.03
        return [index for index in self.runs(wide) if len(index) * self.ds >= min_zone]

    def lead_line(self, need, bay=0.25, approach=1.5, min_zone=1.0, kappa=1.0, pass_zone=0.8):
        """前車的固定路線（每格的橫向座標）：在「兩台車合起來擠得過」的路段靠到一側，把另一側留給後車。

        前車如果全程走在參考線正中間，內側的空間就浪費了，外側也不夠後車並排。
        need：並排時兩車中心的橫向距離；bay：前車最多往旁邊靠多少。
        「超車側的可用空間 + 前車靠邊的量 >= need」連續 min_zone 公尺以上的路段才靠邊；
        從那之前 approach 公尺開始平順地靠過去，之後平順回到參考線（kappa：橫移的平順程度）。
        其餘路段就是參考線本身。
        只留下「靠邊之後後車真的可以並排」（pass_runs，連續 pass_zone 公尺以上）的那幾段：其他地方靠邊沒有用，
        只會讓前車離牆更近（沒有任何可並排路段的地圖，前車就全程走參考線）。
        整圈都夠寬時整圈都靠邊、整圈都可以超（以前整圈都夠寬反而被當成「沒有路段」，寬的場地永遠不超車）。
        """
        zones = {}
        for side in (1, -1):
            zone = self.room[side] + np.minimum(bay, self.raw[-side]) >= need
            for index in self.runs(zone):            # 太短的路段不算
                if len(index) * self.ds < min_zone:
                    zone[index] = False
            zones[side] = zone
        # 整張地圖只用一側超車（可以並排的路段比較長的那一側；那一側靠了之後後車還是不能並排，才換另一側）：
        # 前車永遠靠同一邊，兩側的偏移也不會互相抵銷
        for side in sorted((k for k in zones if zones[k].any()), key=lambda k: -zones[k].sum()):
            zone = zones[side]
            line = self._bay_line(zone, side, bay, approach, kappa)
            runs = self.pass_runs(side, line, need, pass_zone)
            if not runs:
                continue
            ok = np.zeros(self.n, bool)
            for index in runs:
                ok[index] = True
            keep = zone.copy()
            for index in self.runs(zone):            # 跟可並排路段沒有重疊的靠邊路段拿掉
                if not ok[index].any():
                    keep[index] = False
            if (keep != zone).any():
                line = self._bay_line(keep, side, bay, approach, kappa)
                if not self.pass_runs(side, line, need, pass_zone):
                    continue
            return line
        return np.zeros(self.n)

    def _bay_line(self, zone, side, bay, approach, kappa):
        """zone（布林陣列）那幾段往 -side 靠 min(bay, 那一側的空間)，之前 approach 公尺開始平順地靠過去。"""
        give = np.minimum(bay, self.raw[-side])
        near = zone.copy()
        for j in range(1, int(approach / self.ds) + 1):
            near |= np.roll(zone, -j)
        b = reachable(np.where(near, give, 0.0), self.ds, 0.0, kappa)
        width = max(1, int(round(0.15 / self.ds)))
        kernel = np.ones(2 * width + 1) / (2 * width + 1)
        smooth = np.convolve(np.r_[b[-width:], b, b[:width]], kernel, 'valid')
        return -side * np.minimum(b, smooth)         # 只把尖角磨圓，不會超出原本的範圍

    def lane(self, side, offset, s):
        """車道中心的橫向座標（有正負號）：離參考線 offset，但不超出那一側的可用空間。

        offset 可以是一個數字（整圈一樣），或每格一個值的陣列（超車道：跟著前車的路線變）。
        「爬升到 offset 就變平」的轉折要磨圓：路徑在那裡突然轉向，車子會衝過頭、往牆那一側多跑幾公分。
        做法是跟前後 0.3 m 的平均取較小的那個，只會往參考線這一側收，不會超出可用空間。
        """
        s = np.asarray(s, float)
        if not side:
            return np.zeros_like(s)
        table = np.ndim(offset) > 0

        def want(q):
            return np.minimum(self._at(offset, q) if table else offset, self.room_at(side, q))
        base = want(s)
        near = sum(want(s + k) for k in (-0.3, -0.15, 0.15, 0.3))
        return side * np.minimum(base, (base + near) / 5.0)

    def lateral(self, s, side=0, offset=0.0, shift=None):
        """路徑在 s 的橫向座標 = 車道 + 還沒收完的換道差距。shift = (換道起點 s, 起點的差距, 換道長度)。"""
        d = self.lane(side, offset, s)
        if shift is not None:
            s_a, delta, blend = shift
            # 從換道起點往前幾公尺（環狀）。不能用 ahead()：它超過半圈就折回負值，長路徑的尾端會被當成
            # 「還在起點後面」而跳回換道前的橫向位置。只有起點後方 1 m 以內才算後面
            run = np.mod(s - s_a, self.L)
            u = np.where(run > self.L - 1.0, 0.0, np.clip(run / blend, 0.0, 1.0))
            d = d + delta * (1.0 - u * u * (3.0 - 2.0 * u))
        return d

    def path(self, s0, side=0, offset=0.0, shift=None, length=2.25, n=101, min_arc=2.2):
        """從 s0 往前的一段路徑（map 座標 xy[n,2]）。

        路徑的形狀只跟「車道」和「換道起點」有關，跟車子當下的位置、車頭方向無關：
        每 0.1 秒重新發布時是同一條線往前延伸，橫向誤差交給 Pure Pursuit 修正。
        （原版候選路徑每次都從車子目前的位置和車頭方向出發，彎道上會一路往外飄到牆邊。）
        彎道內側的路徑比參考線短，Pure Pursuit 需要夠長的路徑，所以不夠長時把 s 範圍拉長。
        """
        for _ in range(3):
            s = s0 + np.linspace(0.0, length, n)
            d = self.lateral(s, side, offset, shift)
            ref, tangent = self.sample(s)[:2]
            xy = ref + d[:, None] * np.column_stack((-tangent[:, 1], tangent[:, 0]))
            arc = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
            if arc >= min_arc or length >= 3.5:
                break
            length = min(3.5, length * min_arc / max(arc, 0.5) * 1.05)
        return xy

    def preview(self, side, offset, gap, s_e, d_e, lead_d, v_cruise, v_l, *, sep, span, return_gap,
                shift=None, v_e=None, accel=1.5, decel=1.5, lag=0.1, buffer=0.03, dt=0.1, horizon_s=14.0,
                wait_s=0.0, slow=1.0):
        """整段預演：前車等速往前，後車照這條車道走，能不能在車道變窄之前完全超過？

        gap：前車在前方幾公尺（沿參考線）；sep：兩車圓盤中心至少要相距多遠；
        span：車身中心到最前 / 最後圓盤中心的距離總和（兩台車各 length / 3）。
        lead_d：前車的橫向位置，一個數字，或每格一個值的陣列（前車沿這條線走）。
        v_l：前車的車速（車身實際速度）。前車走在彎道內側時，沿參考線的進度比車速快（除以 1 - 曲率 × 橫向位置），
        預演要用進度來算，否則會低估前車、超到一半才發現來不及。
        v_cruise：自車的速度上限，一個數字，或每格一個值的陣列（沿賽道的速度上限：彎道慢、直線快）；
        shift：目前的換道（None = 從現在的位置 d_e 開始換）；v_e：自車現在的速度（None = 已經在速度上限），
        以 accel 加速、超過上限時以 decel 減速；lag：實際橫向位置落後路徑多少公尺（Pure Pursuit 的延遲）；
        slow：自車實際車速是指令的幾成（車速校正有誤差、輪子打滑時，實際會比指令慢）。
        回傳 (可行, 說明 dict)。
        """
        if shift is None:
            delta = d_e - float(self.lane(side, offset, s_e))
            shift = (s_e, delta, blend_length(delta))
        ds = self.ds
        grid = np.arange(int(min(float(np.max(v_cruise)) * horizon_s + 1.0, self.L) / ds) + 2) * ds
        cap = self._at(v_cruise, s_e + grid) if np.ndim(v_cruise) > 0 else np.full(len(grid), float(v_cruise))
        cap = cap * slow
        plan = self.lateral(s_e + grid, side, offset, shift)     # 路徑的橫向座標，每 ds 一格
        kappa = self.kappa_at(s_e + grid)
        d_lead = self._at(lead_d, s_e + gap + grid) if np.ndim(lead_d) > 0 else np.full(len(grid), float(lead_d))
        lead_jac = np.maximum(0.3, 1.0 - self.kappa_at(s_e + gap + grid) * d_lead)
        last = len(grid) - 1
        x = float(gap)                      # 前車 - 自車（沿 s）
        run, d, t, vl = 0.0, float(d_e), 0.0, max(0.0, float(v_l))
        v = float(cap[0] if v_e is None else max(0.0, v_e))
        lead_travel, waited = 0.0, None
        limit = (sep + buffer) ** 2

        def clear(x_, d_, travel):
            along = max(0.0, abs(x_) - span)
            return (d_ - d_lead[min(last, int(travel / ds))]) ** 2 + along * along >= limit

        while t < horizon_s and run < grid[last] - 0.5:
            top = cap[min(last, int(run / ds))]
            v = min(top, v + accel * dt) if v <= top else max(top, v - decel * dt)
            jac = max(0.3, 1.0 - kappa[min(last, int(run / ds))] * d)
            lead_step = vl * dt / lead_jac[min(last, int(lead_travel / ds))]
            travel = lead_travel + lead_step
            # 後車照速度上限一路加速過去。還在前車後面時最多可以放慢等 wait_s 秒（等超車道拉出去）；
            # 要等更久就是還太早：繼續跟車，晚一點再開始。
            # （等太久的話，實車在超車道上慢慢跟的位置和時間會跟預演差很多，超到一半才發現來不及。）
            moved = False
            may_wait = x > span and (waited is None or t - waited < wait_s)
            for frac in ((1.0, 0.5, 0.25) if may_wait else (1.0,)):
                step = max(v * frac, 0.1) / jac * dt
                d_new = float(plan[min(last, int(max(0.0, run + step - lag) / ds))])
                x_new = x + lead_step - step
                if clear(x_new, d_new, travel):
                    run, d, x, moved = run + step, d_new, x_new, True
                    if frac < 1.0:               # 從第一次放慢算起 wait_s 秒內可以再放慢；之後就不行
                        v, waited = max(v * frac, 0.1), t if waited is None else waited
                    break
            if not moved:
                return False, dict(reason='blocked' if x > span else 'lane_closes',
                                   t=round(t, 2), gap=round(x, 2), lead_travel=round(lead_travel, 2))
            lead_travel = travel
            t += dt
            if x <= -return_gap:
                return True, dict(reason='ok', t=round(t, 2), lead_travel=round(lead_travel, 2))
        return False, dict(reason='timeout', t=round(t, 2), gap=round(x, 2), lead_travel=round(lead_travel, 2))


class LaneSelector:
    """每 0.1 秒呼叫一次：決定走哪一條路徑、多快。狀態只有幾個純量和小 tuple，可以用 copy() 複製。

    evaluate(xy, speed) -> dict(safe, reason, min_pair_clearance_m, ...) 由呼叫端提供
    （原版 SingleTrackRollout：單軌模型 + Pure Pursuit 往前模擬，檢查撞牆、撞前車）。

    回傳的 mode：cruise 巡航、follow 跟車、pass 超車、return 回參考線；車子要停的時候 speed = 0
    （xy 是煞車時繼續沿著修正方向的路徑：直接把方向盤回正的話，在彎道外側會直直滑向牆）：
        follow_wait  前車停著，在後面等
        pass_wait    超車超到一半走不下去（還跟前車並排）：先停住，等前車走遠
        yield        其他原因找不到安全的路徑
    """

    def __init__(self, lanes, cruise_speed, *, ego_length=0.51, ego_width=0.27, lead_length=0.51,
                 lead_width=0.27, pair_clearance=PAIR_CLEARANCE, follow_gap=1.2, return_gap=0.9, lane_buffer=0.06,
                 confirm_cycles=2, retry_s=3.0, path_length=2.0, ego_accel=1.5, lead_bay=0.25,
                 speed_margin=0.05, ramp_in=1.5, zone_hold=1.0, ramp_out=1.5, min_zone=0.8, max_pass_s=7.0,
                 line_tolerance=0.12, speed_tolerance=0.12, distrust_s=2.0,
                 pass_speed=0.0, speed_step=0.2, lat_accel=1.5, brake=1.5, speed_table=None, wait_s=1.0,
                 start_buffer=0.04, speed_trust=0.94, feasible_lane=False, stop_check=False):
        self.lanes = lanes
        self.cruise_speed = float(cruise_speed)
        self.sep, self.span, self.need = pair_geometry(
            ego_length, ego_width, lead_length, lead_width, pair_clearance, lane_buffer)
        self.follow_gap, self.return_gap = float(follow_gap), float(return_gap)
        self.confirm_cycles, self.retry_s = int(confirm_cycles), retry_s
        self.path_length = path_length
        self.ego_accel = float(ego_accel)
        self.speed_margin = float(speed_margin)
        self.max_pass_s = float(max_pass_s)
        self.line_tolerance, self.speed_tolerance = float(line_tolerance), float(speed_tolerance)
        self.distrust_s = float(distrust_s)
        # 前車的固定路線（前車照 refline.py 匯出的 CSV 走時才準；實際位置每一輪都會再核對）
        self.line = lanes.lead_line(self.need, lead_bay) if lead_bay > 0 else np.zeros(lanes.n)
        # 超車道只在「可以並排的路段」（zones）才往外：之前 ramp_in 公尺平順地拉出去，之後 zone_hold 公尺維持、
        # 再用 ramp_out 公尺收回來；其餘路段就是參考線。
        # （整圈都貼著可用空間的邊緣走的話，在急彎外側車子追不準，會被帶到牆邊。）
        self.gate, self.zones = {}, {}
        smooth = lambda u: u * u * (3.0 - 2.0 * u)     # noqa: E731
        for side in (1, -1):
            gate, n, ds = np.zeros(lanes.n), lanes.n, lanes.ds
            self.zones[side] = []
            for index in lanes.pass_runs(side, self.line, self.need, min_zone):   # 整圈都夠寬 = 一個整圈的路段
                self.zones[side].append((float(lanes.s[index[0]]), float(lanes.s[index[-1]])))
                gate[index] = 1.0
                for k in range(1, int((zone_hold + ramp_out) / ds) + 1):
                    j = (index[-1] + k) % n
                    gate[j] = max(gate[j], 1.0 - smooth(min(1.0, max(0.0, k * ds - zone_hold) / ramp_out)))
                for k in range(1, int(ramp_in / ds) + 1):
                    j = (index[0] - k) % n
                    gate[j] = max(gate[j], 1.0 - smooth(k * ds / ramp_in))
            self.gate[side] = gate
        # feasible_lane：超車道修成車子轉得過去的形狀（LaneMap.feasible），換道的長度也照「剩下多少曲率可以用」算
        # stop_check：要停車時附的路徑從幾條候選裡挑「照它煞停」最安全的（stop_path）
        self.feasible_lane, self.stop_check = bool(feasible_lane), bool(stop_check)
        self._lanes_cache = {}
        # 超車時的速度：不是固定值。pass_max 是允許的最高速（0 = 跟巡航一樣），每次要超車時從 ladder 裡
        # 由慢到快找「預演可行」的最低速度，再多留一級（見 pass_window）。前車越快，選到的速度越高；
        # 最高速也超不過去就繼續跟車。
        self.pass_max = max(self.cruise_speed, float(pass_speed))
        steps = int(math.ceil((self.pass_max - self.cruise_speed) / speed_step - 1e-9))
        self.ladder = [min(self.pass_max, self.cruise_speed + speed_step * k) for k in range(steps + 1)]
        self.brake, self.wait_s = float(brake), float(wait_s)
        # 開始超車時，預演裡兩車的距離要比最小間距多這麼多（超車途中重新預演只要求 0.03；
        # 超車道本身只比最小間距多 lane_buffer = 0.06，所以這個值不能到 0.06）：
        # 剛好擦著最小間距的計畫，實車一有追蹤誤差就會被 rollout 拒絕、超到一半放慢或停住
        self.start_buffer = float(start_buffer)
        self.speed_trust = float(speed_trust)
        # 超車道上每一格的速度上限：彎道依側向加速度 lat_accel 限速（v² |曲率| <= lat_accel），
        # 超車道收回參考線的地方回到巡航速度，之前要來得及用 brake 減速
        self.cap = {side: self.lane_speed_limit(side, lat_accel) for side in (1, -1)}
        self.speed_table = sorted(speed_table or [])     # [(前車車速, 後車超車至少要多快 / None), ...]：只用來顯示
        self.allow_pass = True               # 外部（定位 / 對手檢查）可以暫時禁止開始超車
        self.reset()

    def lane_speed_limit(self, side, lat_accel):
        lanes, n = self.lanes, self.lanes.n
        if not self.zones[side] or self.pass_max <= self.cruise_speed:
            return np.full(n, self.cruise_speed)
        d = lanes.lane(side, self.pass_lane(side, 0.0), lanes.s)
        ref, tangent = lanes.sample(lanes.s)[:2]
        xy = ref + d[:, None] * np.column_stack((-tangent[:, 1], tangent[:, 0]))
        step = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
        heading = np.arctan2(step[:, 1], step[:, 0])
        turn = np.roll(heading, -1) - np.roll(heading, 1)
        turn = (turn + math.pi) % (2.0 * math.pi) - math.pi
        kappa = np.abs(turn) / np.maximum(np.hypot(step[:, 0], step[:, 1]), 1e-6)
        width = max(1, int(round(0.15 / lanes.ds)))
        kernel = np.ones(2 * width + 1) / (2 * width + 1)
        kappa = np.convolve(np.r_[kappa[-width:], kappa, kappa[:width]], kernel, 'valid')
        cap = np.clip(np.sqrt(lat_accel / np.maximum(kappa, 1e-3)), self.cruise_speed, self.pass_max)
        cap = np.where(self.gate[side] > 0.0, cap, self.cruise_speed)
        for _ in range(2):                   # 往回推：前面要慢下來的地方，之前就要開始減速
            for i in range(n - 1, -1, -1):
                cap[i] = min(cap[i], math.sqrt(cap[(i + 1) % n] ** 2 + 2.0 * self.brake * lanes.ds))
        return cap

    def reset(self):
        self.mode = 'cruise'
        self.side = None                     # 超車中走哪一側：+1 左、-1 右
        self.offset = 0.0                    # 超車道比「前車路線 + need」再往外多少（前車偏離它的路線時）
        self.anchor = None                   # 目前這條路徑：(車道 key, side, offset, (換道起點 s, 差距, 長度))
        self.pass_top = self.cruise_speed    # 這次超車選的速度上限
        self.retry_after = 0.0
        self.pending = 0                     # 連續幾輪預演可行
        self.bad_preview = 0
        self.completed_passes = 0
        self.aborted_passes = 0
        self.last_abort = ''
        self.seen = {'lead': (), 'ego': ()}  # 最近 2 秒的 (時間, s, 車速)：檢查定位 / 通訊資料合不合理
        self.distrust_until, self.distrust_reason = 0.0, ''

    # ---------------- 工具 ----------------
    def line_at(self, s):
        return float(self.lanes._at(self.line, s))

    def pass_lane(self, side, extra):
        """超車道（每格離參考線多遠）：前車路線往 side 那一側 need 公尺再加 extra，不超出可用空間；
        只在可以並排的路段附近才往外（gate）。"""
        target = np.maximum(0.25, side * self.line + self.need + extra)
        table = np.minimum(target, self.lanes.room[side]) * self.gate[side]
        if not self.feasible_lane:
            return table
        key = (side, round(float(extra), 3))
        if key not in self._lanes_cache:
            if len(self._lanes_cache) > 32:
                self._lanes_cache.clear()
            self._lanes_cache[key] = self.lanes.feasible(side, table)
        return self._lanes_cache[key]

    def blend(self, offset, side, s, delta):
        """從目前的橫向位置換到車道（差 delta）要用多長的路。

        feasible_lane 時：換道的橫向二次微分會加在路徑曲率上，所以上限是「車子的曲率極限 - 那條車道本身的曲率」
        （往前 3 m 內最緊的地方，左右分開算；至少 0.3），而不是固定的 SHIFT_KAPPA。急彎裡換道就換得比較慢。
        """
        if not self.feasible_lane:
            return blend_length(delta)
        lanes = self.lanes
        signed = side * np.asarray(offset, float) if np.ndim(offset) > 0 and side else np.zeros(lanes.n)
        kappa = lanes.curvature(signed)
        index = (int(round(np.mod(s, lanes.L) / lanes.ds)) + np.arange(int(3.0 / lanes.ds))) % lanes.n
        left, right = lanes.steer_kappa
        budget = max(0.3, min(float((left - kappa[index]).min()), float((right + kappa[index]).min())))
        return float(np.clip(math.sqrt(6.0 * abs(delta) / min(SHIFT_KAPPA, budget)), 0.8, 3.0))

    def follow_speed(self, gap, lead_speed):
        return float(np.clip(lead_speed + 0.7 * (gap - self.follow_gap), 0.0, self.cruise_speed))

    @staticmethod
    def fastest(evaluate, xy, speeds):
        """從快到慢找第一個安全的速度。回傳 (速度, 結果) 或 (None, 最後一個結果)。"""
        result = None
        for v in speeds:
            if v <= 0.02:
                continue
            result = evaluate(xy, v)
            if result['safe']:
                return v, result
        return None, result

    def speeds(self, top=None):
        top = self.cruise_speed if top is None else top
        return sorted({round(top * f, 3) for f in SPEED_STEPS}, reverse=True)

    def lane_speed(self, side, s):
        """超車道上現在可以開多快：這次超車選的速度，和前方 0.2 m 處的速度上限取小的。"""
        return float(min(self.pass_top, self.lanes._at(self.cap[side], s + 0.2)))

    def faster(self):
        """這次超車的速度往上調一級（最高到 pass_max）。"""
        higher = [v for v in self.ladder if v > self.pass_top + 1e-6]
        self.pass_top = higher[0] if higher else self.pass_max

    def need_speed(self, v_lead):
        """前車這個車速時，後車超車至少要多快（查 speed_table；沒有表、或查不到回傳 None；-1 = 再快也超不過）。"""
        best = None
        for v, need in self.speed_table:
            if v >= v_lead - 0.025:
                best = -1.0 if need is None else need
                break
        return best

    def route(self, key, s, d, side=0, extra=0.0, reach=1.0):
        """車道 key 的路徑。回傳 (xy, anchor)；選中的那一條的 anchor 要存回 self.anchor。

        同一條車道沿用上一輪的換道起點；換車道、車道位置變了、或車子離路徑太遠才從目前位置重新開始換道。
        key：'ref' 參考線、'pass' 超車道、'wide' 一直貼著 side 那一側可用空間的邊緣（不照超車道收回參考線）。
        reach：路徑長度是平常的幾倍（超車時速度比巡航快，路徑要跟著加長）。
        """
        length = self.path_length * max(1.0, reach) + PATH_BEHIND     # 開得快，路徑就長一點（看得一樣久）
        a = self.anchor
        if a is not None and a[0] == key and a[1] == side and abs(a[2] - extra) <= 0.04:
            extra = a[2]
        else:
            a = None
        offset = (self.lanes.room[side] if key == 'wide' else self.pass_lane(side, extra)) if side else 0.0
        if a is None or abs(d - float(self.lanes.lateral(s, side, offset, a[3]))) > 0.2:
            delta = d - float(self.lanes.lane(side, offset, s))
            a = (key, side, extra, (s, delta, self.blend(offset, side, s, delta)))
        elif a[3] is not None and float(self.lanes.ahead(s - PATH_BEHIND, a[3][0])) >= a[3][2]:
            # 換道已經走完：不再帶著換道起點。ahead() 是環狀的，留著的話半圈之後會折回負值，
            # 路徑又跳回換道起點的橫向位置（車子會莫名其妙往旁邊開）
            a = (key, side, extra, None)
        return self.lanes.path(s - PATH_BEHIND, side, offset, a[3], length), a

    def preview(self, side, extra, gap, s, d, v_ego, line_err, v_lead, shift=None, top=None, horizon_s=14.0,
                buffer=0.03, slow=1.0):
        cap = np.minimum(self.cap[side], self.pass_max if top is None else top)
        offset = self.pass_lane(side, extra)
        if shift is None and self.feasible_lane:
            delta = d - float(self.lanes.lane(side, offset, s))
            shift = (s, delta, self.blend(offset, side, s, delta))
        return self.lanes.preview(
            side, offset, gap, s, d, self.line + line_err, cap, v_lead,
            sep=self.sep, span=self.span, return_gap=self.return_gap, shift=shift,
            v_e=v_ego, accel=self.ego_accel, decel=self.brake, horizon_s=horizon_s, wait_s=self.wait_s,
            buffer=buffer, slow=slow)

    def check_inputs(self, now, ego, lead, line_err):
        """兩台車的資料合不合理（定位跳動 / 卡住、前車沒有照它的路線走、車速不穩）。

        回傳有問題的原因（空字串 = 正常）。有問題時 distrust_s 秒內不開始超車，還沒並排的超車也放棄。
        這些檢查只看「超車需要的前提」：前車的位置可信、前車照固定路線等速走。跟車不受影響。
            lead_pose_jump / ego_pose_jump  賽道進度的變化跟車速對不起來（定位跳到別處，或卡住不動）
            lead_off_line                   前車離它的固定路線超過 line_tolerance（路線檔不一致？定位偏了？）
            lead_speed_unsteady             前車 2 秒內車速變化超過 speed_tolerance（不是等速）
            lead_stopped                    前車停著（車速 < 0.1 m/s）
        """
        issue, seen = '', {}
        for name, s_now, v_now in (('lead', lead['s'], max(0.0, lead['speed'])), ('ego', ego['s'], ego['speed'])):
            hist = tuple(h for h in self.seen[name] if 0.0 < now - h[0] <= 2.0) + ((now, s_now, v_now),)
            seen[name] = hist
            if len(hist) < 2 or issue:
                continue
            (t1, s1, v1), (t0, s0, _) = hist[-2], hist[0]
            step = float(self.lanes.ahead(s_now, s1)) - 0.5 * (v1 + v_now) * (now - t1)
            # 一步就差這麼多：跳動（兩筆資料隔得久、又走在彎道外側時，進度本來就會比車速少，容許值跟著放大）
            if abs(step) > 0.3 + 0.4 * 0.5 * (v1 + v_now) * (now - t1):
                issue = name + '_pose_jump'
            elif now - t0 >= 1.5:
                expect = float(np.mean([h[2] for h in hist])) * (now - t0)
                # 走在彎道外側時賽道進度會比實際走的距離少（最多少四成），所以容許誤差跟著距離放大
                if abs(float(self.lanes.ahead(s_now, s0)) - expect) > 0.2 + 0.4 * expect:
                    issue = name + '_pose_jump'
            if not issue and name == 'lead' and now - t0 >= 1.0:
                speeds = [h[2] for h in hist]
                if max(speeds) - min(speeds) > self.speed_tolerance:
                    issue = 'lead_speed_unsteady'
            if not issue and name == 'lead' and v_now < 0.1:
                issue = 'lead_stopped'      # 前車停著：它隨時會再起步（而且不會讓路），不能當成「等速 0」去超
        self.seen = seen
        if not issue and abs(line_err) > self.line_tolerance:
            issue = 'lead_off_line'
        if issue:
            self.distrust_until, self.distrust_reason = now + self.distrust_s, issue
        return issue

    # ---------------- 主流程 ----------------
    def __call__(self, ego, lead, evaluate):
        """ego：dict(time, s, d, e_psi, speed)；lead：dict(s, d, speed, gap)，
        gap 是未取餘數的圈數差（前車在前方為正）。"""
        now = ego['time']
        gap = wrap_gap(lead['gap'], self.lanes.L)
        s, d = ego['s'], ego['d']
        v_lead = max(0.0, lead['speed'])
        cruise = self.cruise_speed
        line_err = lead['d'] - self.line_at(lead['s'])      # 前車離它的固定路線多遠（往左為正）
        info = dict(gap=round(gap, 3), side=self.side, preview=None, note='', rejected=[],
                    lead_line_err=round(line_err, 3))
        self.check_inputs(now, ego, lead, line_err)
        distrust = self.distrust_reason if now < self.distrust_until else ''
        info['distrust'] = distrust
        check = evaluate

        def evaluate(xy, speed, relaxed=False):    # 記下被拒絕的路徑和原因（診斷用，最多 6 筆）
            result = check(xy, speed, relaxed) if relaxed else check(xy, speed)
            if not result['safe'] and len(info['rejected']) < 6:
                info['rejected'].append(f"{round(float(xy[-1][0]), 2)},{round(float(xy[-1][1]), 2)}@{speed:.2f}:"
                                        f"{result.get('reason')}@{result.get('first_rejection_s')}")
            return result

        side_now = self.side                 # 停車時挑煞車路徑用（這一輪開始時在哪一側超車）
        ref_xy, ref_anchor = self.route('ref', s, d)
        selected = None                      # (模式, 路徑, 速度, 編號, anchor)
        wait = ''
        hold_xy = ref_xy                     # 要停車時，煞車途中繼續沿著這條路徑修正方向

        if self.side is not None:
            # 前車往超車道這一側偏離它的路線時，超車道跟著往外移（只增不減，避免隨雜訊來回動）
            if gap > -self.span:
                self.offset = max(self.offset, self.side * line_err)
            reach = self.pass_top / self.cruise_speed
            lane_xy, lane_anchor = self.route('pass', s, d, self.side, self.offset, reach)
            cid = 5 if self.side > 0 else 1
            hold_xy = lane_xy
            # 可以放棄的條件：還沒跟前車重疊，而且來得及在追上前車之前煞到跟它一樣快（含 0.2 秒反應時間）。
            # 高速接近到一半才放棄的話，車子會邊煞車邊切回參考線、停在前車的斜後方，兩車只剩十幾公分。
            # 來不及的話就只能繼續留在超車道上（橫向已經錯開），速度交給 rollout 決定
            closing = max(0.0, ego['speed'] - v_lead)
            behind = gap > self.span + 0.25 + closing * closing / (2.0 * self.brake) + 0.2 * closing
            if gap <= -self.return_gap:
                v, _ = self.fastest(evaluate, ref_xy, self.speeds())
                if v is not None:
                    selected = ('return', ref_xy, v, 3, ref_anchor)
                    if abs(d) < 0.08 and abs(ego['e_psi']) < 0.15:
                        self.side = None
                        self.completed_passes += 1
                        selected = ('cruise', ref_xy, v, 3, ref_anchor)
            abort = ''
            if selected is None and behind:
                ok, why = self.preview(self.side, self.offset, gap, s, d, ego['speed'], line_err, v_lead,
                                       shift=lane_anchor[3], top=self.pass_top)
                info['preview'] = why
                self.bad_preview = 0 if ok else self.bad_preview + 1
                if distrust:
                    abort = 'unreliable:' + distrust
                elif self.bad_preview >= 5:
                    abort = 'pass_window_missed'
            if selected is None and not behind and gap > -self.return_gap and self.pass_top < self.pass_max:
                # 已經並排、不能放棄了：照現在的速度來不及在車道收回之前超完的話，往上加速（一輪加一級）。
                # 開始超車時選的是「夠用的最低速度」，實車只要比預演慢一點就會不夠
                if not self.preview(self.side, self.offset, gap, s, d, ego['speed'], line_err, v_lead,
                                    shift=lane_anchor[3], top=self.pass_top, buffer=0.0)[0]:
                    self.faster()
                    lane_xy, lane_anchor = self.route('pass', s, d, self.side, self.offset,
                                                      self.pass_top / self.cruise_speed)
                    hold_xy = lane_xy
            if selected is None and not abort:
                speeds = self.speeds(self.lane_speed(self.side, s))
                if gap > 0.0 and v_lead > 0.1:
                    # 還在前車後面：快的速度都不安全時，先用比前車慢一點的速度在超車道上跟著（不要直接停車）
                    speeds = sorted(set(speeds) | {round(0.9 * v_lead, 3)}, reverse=True)
                v, result = self.fastest(evaluate, lane_xy, speeds)
                if v is not None:
                    selected = ('pass', lane_xy, v, cid, lane_anchor)
                elif behind:
                    abort = 'lane_blocked:' + str(result and result.get('reason'))
                else:
                    # 已經跟前車並排或超到前面，車道走不下去：能安全回參考線就回，不行就停住等前車走遠
                    if gap < -self.span:
                        v, _ = self.fastest(evaluate, ref_xy, self.speeds()[1:])
                        if v is not None:
                            selected = ('return', ref_xy, v, 3, ref_anchor)
                    if selected is None and gap < self.span:
                        # 超車道要收回參考線了，但還沒超完：不往前車那邊收，貼著這一側可用空間的邊緣繼續往前。
                        # （停在原地等的話，不讓路的前車會從旁邊十公分擦過去；自己比前車快，往前走才會拉開）
                        wide_xy, wide_anchor = self.route('wide', s, d, self.side, 0.0,
                                                          self.pass_top / self.cruise_speed)
                        v, _ = self.fastest(evaluate, wide_xy, speeds)
                        if v is not None:
                            selected = ('pass', wide_xy, v, cid, wide_anchor)
                            info['note'] = 'keep_side'
                    if selected is None:
                        info['note'] = 'lane_blocked:' + str(result and result.get('reason'))
                        # 留在超車道上用最慢的速度走（離牆餘裕縮到最小，兩車間距不變）；這樣也不安全才停車。
                        # 直接停車的話 Pure Pursuit 會把路徑丟掉，車子不再沿著超車道修正方向
                        if evaluate(lane_xy, min(speeds), relaxed=True)['safe']:
                            selected = ('pass', lane_xy, min(speeds), cid, lane_anchor)
                        else:
                            wait = 'pass_wait'
            if selected is None and abort and ego['speed'] > v_lead + 0.2:
                # 放棄 = 切回參考線、到前車正後方跟車。車速還比前車快很多時，先確認這樣走得通；
                # 走不通就留在超車道上（橫向跟前車錯開）減速到比前車慢，下一輪再放棄
                target = self.follow_speed(gap, v_lead)
                v, _ = self.fastest(evaluate, ref_xy, sorted(
                    {target, min(target, v_lead), 0.5 * min(target, v_lead)}, reverse=True))
                if v is None:
                    v, _ = self.fastest(evaluate, lane_xy, [round(0.9 * v_lead, 3), round(0.5 * v_lead, 3)])
                    if v is not None:
                        selected = ('pass', lane_xy, v, cid, lane_anchor)
                        info['note'] = 'slowing_to_abort:' + abort
                        abort = ''
            if selected is None and abort:
                hold_xy = ref_xy
                self.side, self.pending, self.bad_preview = None, 0, 0
                self.retry_after = now + self.retry_s
                self.aborted_passes += 1
                self.last_abort = abort
                info['note'] = abort

        if self.side is None and selected is None:
            v, result = self.fastest(evaluate, ref_xy, [cruise])
            target = self.follow_speed(gap, v_lead)
            hold = self.mode == 'follow' and 0.0 < gap < self.follow_gap + 0.25 and target < cruise
            blocked_by_lead = v is None and result is not None and result.get('reason') == 'predicted_pair_clearance'
            if v is not None and not hold:
                selected = ('cruise', ref_xy, v, 3, ref_anchor)
            elif gap > 0.0 and (blocked_by_lead or hold):
                options, why = self.pass_window(gap, s, d, ego['speed'], line_err, v_lead, now)
                info['preview'] = why
                if not options:
                    info['need_speed'] = self.need_speed(v_lead)
                for side, extra, detail in options:
                    self.pass_top = detail['top']
                    lane_xy, lane_anchor = self.route('pass', s, d, side, extra, self.pass_top / cruise)
                    v, _ = self.fastest(evaluate, lane_xy, self.speeds(self.lane_speed(side, s)))
                    if v is not None:
                        self.side, self.offset = side, extra
                        self.pending, self.bad_preview = 0, 0
                        selected = ('pass', lane_xy, v, 5 if side > 0 else 1, lane_anchor)
                        break
                if selected is None:
                    v, _ = self.fastest(evaluate, ref_xy, sorted(
                        {target, min(target, v_lead), 0.5 * min(target, v_lead)}, reverse=True))
                    if v is not None:
                        selected = ('follow', ref_xy, v, 3, ref_anchor)
                    elif target <= 0.02 or v_lead <= 0.05:
                        wait = 'follow_wait'         # 前車停著、已經在跟車距離：原地等
            if selected is None and not wait:
                # 不是被前車擋住（例如停在路邊、車頭歪了、彎道太急）：放慢沿參考線走回去
                mode = 'cruise' if gap <= 0.0 or gap > 2.5 else 'follow'
                v, _ = self.fastest(evaluate, ref_xy, self.speeds()[1:])
                if v is not None:
                    selected = (mode, ref_xy, v, 3, ref_anchor)
                else:
                    # 離牆太近：預測的離牆餘裕不夠，所有速度都被拒絕。直接停車的話車子會停在牆邊、永遠出不來，
                    # 所以改用最小的離牆餘裕、最慢的速度沿參考線開回去（兩車間距的要求不變）；這樣也不行才停
                    slow = self.speeds()[-1]
                    if evaluate(ref_xy, slow, relaxed=True)['safe']:
                        selected = (mode, ref_xy, slow, 3, ref_anchor)
                        info['note'] = 'recover'
                    # 這樣也不行就停著等人處理。試過再加一級「只要求車身本體不碰牆」的脫困（escape）：
                    # 在彎比較急的地圖上，車子就是在那一級慢慢移動時擦到牆的，所以拿掉了（寧可停住，不能撞）

        info['side'] = self.side
        if selected is None:
            self.mode = 'follow' if wait == 'follow_wait' else 'pass' if wait else 'yield'
            candidates = [hold_xy, ref_xy] if self.stop_check else [hold_xy]
            if side_now and self.stop_check:
                reach = self.pass_top / cruise
                candidates += [self.route('pass', s, d, side_now, self.offset, reach)[0],
                               self.route('wide', s, d, side_now, 0.0, reach)[0]]
            xy = hold_xy
            if self.stop_check:
                xy, info['stop_path'] = self.stop_path(check, candidates)
            return dict(mode=wait or 'yield', xy=xy, speed=0.0, candidate_id=0, info=info)
        mode, xy, v, cid, self.anchor = selected
        self.mode = mode
        return dict(mode=mode, xy=xy, speed=float(v), candidate_id=cid, info=info)

    @staticmethod
    def stop_path(evaluate, candidates):
        """要停車時附哪一條路徑：煞車途中 Pure Pursuit 會繼續沿著它修正方向（轉向照樣送到輪子上）。

        每一條都用 rollout 檢查「速度 0（照它煞停）」：撞牆 / 撞前車的不要。都不安全時挑最晚出問題、離前車最遠的。
        候選依序是：原本要附的路徑、參考線、（超車中）超車道、貼著己側可用空間邊緣的路徑；分數一樣時用前面的。
        回傳 (路徑, 說明 [安全?, 最早出問題的時間, 離前車最近])。
        """
        best, key = candidates[0], None
        for k, xy in enumerate(candidates):
            result = evaluate(xy, 0.0)
            first = result.get('first_rejection_s')
            score = (bool(result.get('safe')), 9.0 if first is None else float(first),
                     min(9.0, float(result.get('min_pair_clearance_m', 9.0))), -k)
            if key is None or score > key:
                best, key = xy, score
            if key[0] and k == 0:
                break                         # 原本的路徑煞停就安全：不用再試別的
        return best, [key[0], round(key[1], 2), round(key[2], 3)]

    def try_speed(self, top, side, extra, gap, s, d, v_ego, line_err, v_lead):
        """超車速度上限 top 可不可行。兩種情況都要預演得過：
        照量到的車速；以及「前車再快 speed_margin、後車實際只有指令的 speed_trust 成」
        （兩台車的車速換算都有誤差：算得剛剛好的計畫，實車慢個幾 % 就會超到一半車道收掉）。"""
        detail = {}
        for v, slow in ((v_lead, 1.0), (v_lead + self.speed_margin, self.speed_trust)):
            ok, detail = self.preview(side, extra, gap, s, d, v_ego, line_err, v, top=top, slow=slow,
                                      horizon_s=self.max_pass_s + 0.5, buffer=self.start_buffer)
            if not ok:
                return False, detail
        return True, detail

    def plan_pass(self, side, extra, gap, s, d, v_ego, line_err, v_lead):
        """這一側現在超車要用多快。回傳 (可行, 說明)；可行時說明裡的 top 是選到的速度上限。

        速度越快越容易超過（速度上限已經照彎道限速），所以先試最高速：不行就是現在超不過。
        可行的話從最慢的往上找第一個可行的速度（開得慢追蹤比較準），再多留一級當餘裕。
        """
        ok, detail = self.try_speed(self.ladder[-1], side, extra, gap, s, d, v_ego, line_err, v_lead)
        if not ok:
            return False, detail
        choice = len(self.ladder) - 1
        for k in range(len(self.ladder) - 1):
            ok, low = self.try_speed(self.ladder[k], side, extra, gap, s, d, v_ego, line_err, v_lead)
            if ok:
                # 多留一級；但「快一級」不一定可行（預演的結果不是完全單調），不行就用找到的這一級
                choice, detail = k, low
                if k + 1 < len(self.ladder):
                    ok, up = self.try_speed(self.ladder[k + 1], side, extra, gap, s, d, v_ego, line_err, v_lead)
                    if ok:
                        choice, detail = k + 1, up
                break
        return True, dict(detail, top=round(self.ladder[choice], 2))

    def min_pass_speed(self, v_lead, step=0.1):
        """離線分析用：前車以 v_lead 等速走它的路線、後車原本在後面跟車，後車超車至少要多快。

        回傳 (速度, 可以開始超車的前車位置有幾公尺)；最高速 pass_max 也超不過回傳 (None, 0.0)。
        """
        gap = self.follow_gap
        for side in (1, -1):
            if not self.zones[side]:
                continue
            spots = [q for q in np.arange(0.0, self.lanes.L, step)
                     if self.try_speed(self.ladder[-1], side, 0.0, gap, q - gap, 0.0, v_lead, 0.0, v_lead)[0]]
            for top in self.ladder:
                good = [q for q in spots
                        if self.try_speed(top, side, 0.0, gap, q - gap, 0.0, v_lead, 0.0, v_lead)[0]]
                if len(good) * step >= 0.2:          # 窗口至少 0.2 m（前車走過這一段的時間內要完成判斷）
                    return top, round(len(good) * step, 2)
        return None, 0.0

    def pass_window(self, gap, s, d, v_ego, line_err, v_lead, now):
        """現在開始超車可不可行。回傳 ([(哪一側, 超車道外移量, 說明), ...] 依預計時間排序, 說明)。

        說明的 reason：ok 可以、confirming 再確認一輪、其餘是不行的原因：
            pass_inhibited 外部檢查禁止、check_inputs() 的原因（資料不可信）、retry_wait 剛放棄過、too_far 離前車太遠、
            blocked / lane_closes / timeout 預演的結果：切不過去 / 超車道在超完之前變窄 / 太久（還太早，或後車不夠快）
        前車的車速會有一點變化：用「現在的車速」和「再快 speed_margin」兩種都可行才開始（try_speed）。
        超車用多快由 plan_pass 決定（說明裡的 top）。
        """
        why = dict(reason='')
        if not self.allow_pass:
            why['reason'] = 'pass_inhibited'
        elif now < self.distrust_until:
            why['reason'] = self.distrust_reason
        elif now < self.retry_after:
            why['reason'] = 'retry_wait'
        elif gap > self.follow_gap + 1.2:
            why['reason'] = 'too_far'
        if why['reason']:
            self.pending = 0
            return [], why
        feasible = []
        for side in (1, -1):
            if not self.zones[side]:
                why = dict(reason='no_zone') if not feasible and not why['reason'] else why
                continue
            extra = max(0.0, side * line_err)
            ok, detail = self.plan_pass(side, extra, gap, s, d, v_ego, line_err, v_lead)
            detail = dict(detail, side=side)
            if ok:
                feasible.append((side, extra, detail))
            elif not feasible:
                why = detail
        if not feasible:
            self.pending = 0
            return [], why
        feasible.sort(key=lambda item: item[2]['t'])
        self.pending += 1
        if self.pending < self.confirm_cycles:
            return [], dict(feasible[0][2], reason='confirming')
        return feasible, feasible[0][2]
