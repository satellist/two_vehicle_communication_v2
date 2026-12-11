"""模擬世界：地圖、兩台車的物理模型、感測器（定位 TF、VESC、雷達）、ESP-NOW 無線電。

世界只透過「車上真的會有的介面」跟節點互動：
    節點 -> 世界：/commands/motor/speed（ERPM）、/commands/servo/position（0~1）
    世界 -> 節點：TF map->base_link、/sensors/core、/scan、USB 序列埠上的 ESP32 封包
所以節點程式一行都不用為了模擬而改。
"""
import zlib
import collections
import math
import os
import struct
import time as _time

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

import simros
from simros import SIM, REGISTRY, Time

M = lambda name: REGISTRY[name]  # noqa: E731


# ====================================================================================
# 地圖
# ====================================================================================
class GridMap:
    def __init__(self, yaml_path):
        with open(yaml_path, encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta['image'])))
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.img = img
        self.h, self.w = img.shape
        self.free = img >= 250                       # 只有確定是空的才算可走；未知 = 障礙
        self.edt = ndimage.distance_transform_edt(self.free) * self.res   # 到最近障礙格中心的距離

    def cell(self, x, y):
        col = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        row = self.h - 1 - np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        return row, col

    def dist(self, x, y):
        """到最近障礙的距離（m，誤差約半格）；地圖外 = 0。"""
        row, col = self.cell(x, y)
        ok = (row >= 0) & (row < self.h) & (col >= 0) & (col < self.w)
        d = np.zeros(np.shape(row))
        d[ok] = self.edt[row[ok], col[ok]]
        return d

    def raycast(self, x, y, angles, rmax):
        r = np.full(len(angles), 0.03)
        c, s = np.cos(angles), np.sin(angles)
        hit = np.zeros(len(angles), bool)
        active = np.ones(len(angles), bool)
        for _ in range(64):
            d = self.dist(x + r * c, y + r * s)
            newly = active & (d < 0.5 * self.res)
            hit |= newly
            active &= ~newly
            r = np.where(active, r + np.maximum(d - 0.5 * self.res, 0.3 * self.res), r)
            active &= r < rmax
            if not active.any():
                break
        return np.where(hit, r, np.inf)


def rect_corners(cx, cy, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2, width / 2
    return np.array([[cx + c * a - s * b, cy + s * a + c * b]
                     for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))])


def _seg_dist(p, a, b):
    ab, ap = b - a, p - a
    t = np.clip((ap @ ab) / max(ab @ ab, 1e-12), 0.0, 1.0)
    return float(np.hypot(*(ap - t * ab)))


def _inside(p, poly):
    sign = None
    for i in range(4):
        a, b = poly[i], poly[(i + 1) % 4]
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if sign is None:
            sign = cross > 0
        elif (cross > 0) != sign:
            return False
    return True


def rect_distance(r1, r2):
    """兩個矩形（4 個角）之間的最短距離；重疊回傳 0。"""
    if any(_inside(p, r2) for p in r1) or any(_inside(p, r1) for p in r2):
        return 0.0
    best = float('inf')
    for a, b in ((r1, r2), (r2, r1)):
        for p in a:
            for i in range(4):
                best = min(best, _seg_dist(p, b[i], b[(i + 1) % 4]))
    return best


def ray_box(ox, oy, angles, cx, cy, yaw, length, width):
    """雷達射線打到另一台車（矩形）的距離；沒打到 = inf。"""
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = (ox - cx) * c + (oy - cy) * s, -(ox - cx) * s + (oy - cy) * c
    dx, dy = np.cos(angles - yaw), np.sin(angles - yaw)
    with np.errstate(divide='ignore', invalid='ignore'):
        tx1, tx2 = (-length / 2 - px) / dx, (length / 2 - px) / dx
        ty1, ty2 = (-width / 2 - py) / dy, (width / 2 - py) / dy
    tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    ok = (tmax >= tmin) & (tmax > 0) & (tmin > 0)
    return np.where(ok, tmin, np.inf)


# ====================================================================================
# 車子（物理模型 + 感測器）
# ====================================================================================
class CarParams:
    def __init__(self, **kw):
        self.wheelbase = 0.33
        self.length, self.width = 0.51, 0.27
        self.center_offset = 0.17          # 後輪軸 -> 車身中心
        # 底盤（真實值；節點那邊的設定不一定跟這裡一樣，可以故意設成不同來測試）
        self.servo_center = 0.50           # 這個舵機值時前輪是正的
        self.servo_span = 0.35             # 舵機值離中位這麼多 = 打到 steer_max
        self.steer_max = 0.42              # rad
        self.erpm_per_mps = 4532.8         # ERPM / (m/s)
        self.erpm_sign = 1.0               # +1：ERPM 為正時車子往前
        self.accel, self.decel = 2.5, 3.5  # VESC 速度迴路的加減速 m/s²
        self.motor_tau = 0.08
        self.servo_dead, self.servo_tau, self.servo_rate = 0.02, 0.06, 6.0
        # 雷達
        self.laser_x = 0.275               # 後輪軸 -> 雷達
        self.scan_hz, self.scan_beams, self.scan_fov = 20.0, 541, math.radians(270.0)
        self.scan_range, self.scan_noise = 10.0, 0.01
        # 定位（Cartographer 純定位的 TF map->base_link）
        self.tf_hz = 50.0
        self.loc_noise_xy, self.loc_noise_yaw = 0.006, math.radians(0.3)    # 每一筆的白雜訊
        self.loc_drift_xy, self.loc_drift_tau = 0.015, 3.0                   # 緩慢漂移（幅度、時間常數）
        self.loc_forward_bias = 0.0        # 雷達 TF 沒校正：回報的 base_link 往前偏這麼多（m）
        self.loc_lateral_bias = 0.0
        self.core_hz = 50.0
        self.__dict__.update(kw)


class Car:
    def __init__(self, world, name, domain, params, pose):
        self.world, self.name, self.domain, self.p = world, name, domain, params
        self.x, self.y, self.yaw = pose
        self.v, self.delta = 0.0, 0.0
        self.cmd_erpm, self.cmd_servo = 0.0, params.servo_center
        self.servo_hist = collections.deque()      # (時間, 目標轉角)
        self.delta_target = 0.0
        self.drift = np.zeros(2)
        # 種子不能用 hash(name)：Python 的字串 hash 每個行程都不一樣，同一個情境每次跑的雜訊就不同、結果無法重現
        self.rng = np.random.default_rng(zlib.crc32(name.encode()) % 2**31 + world.seed)
        self.loc_fault = None                      # 測試用：(開始, 結束, 種類, 參數)
        self.tf_enabled = True
        self.odo = 0.0
        domain.taps['/commands/motor/speed'].append(self._on_motor)
        domain.taps['/commands/servo/position'].append(self._on_servo)
        SIM.every(1.0 / params.tf_hz, self.publish_tf, start=0.011, domain=domain)
        SIM.every(1.0 / params.core_hz, self.publish_core, start=0.007, domain=domain)
        SIM.every(1.0 / params.scan_hz, self.publish_scan, start=0.013, domain=domain)

    # ---- 指令 ----
    def _on_motor(self, msg):
        self.cmd_erpm = float(msg.data)

    def _on_servo(self, msg):
        self.cmd_servo = float(msg.data)
        p = self.p
        target = -(self.cmd_servo - p.servo_center) / p.servo_span * p.steer_max   # 舵機值變大 = 右轉
        self.servo_hist.append((SIM.t + SIM.offset + p.servo_dead, max(-p.steer_max, min(p.steer_max, target))))

    # ---- 物理 ----
    def step(self, dt):
        p = self.p
        now = SIM.t
        while self.servo_hist and self.servo_hist[0][0] <= now:
            self.delta_target = self.servo_hist.popleft()[1]
        want = self.delta + (self.delta_target - self.delta) * (1.0 - math.exp(-dt / p.servo_tau))
        self.delta += max(-p.servo_rate * dt, min(p.servo_rate * dt, want - self.delta))
        v_cmd = self.cmd_erpm / (p.erpm_per_mps * p.erpm_sign)
        dv = (v_cmd - self.v) * (1.0 - math.exp(-dt / p.motor_tau))
        limit = (p.accel if dv * (1 if self.v >= 0 else -1) > 0 else p.decel) * dt
        self.v += max(-limit, min(limit, dv))
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.v * math.tan(self.delta) / p.wheelbase * dt
        self.yaw = (self.yaw + math.pi) % (2 * math.pi) - math.pi
        self.odo += abs(self.v) * dt

    def center(self):
        o = self.p.center_offset
        return self.x + o * math.cos(self.yaw), self.y + o * math.sin(self.yaw)

    def corners(self):
        return rect_corners(*self.center(), self.yaw, self.p.length, self.p.width)

    def wall_clearance(self):
        c = self.corners()
        pts = np.concatenate([np.linspace(c[i], c[(i + 1) % 4], 8) for i in range(4)])
        return float(self.world.map.dist(pts[:, 0], pts[:, 1]).min() - 0.5 * self.world.map.res)

    # ---- 感測器 ----
    def stamp(self):
        return Time(nanoseconds=SIM.ros_ns(self.domain)).to_msg()

    def reported_pose(self):
        """定位系統回報的 base_link（真值 + 校正誤差 + 漂移 + 雜訊 + 注入的故障）。"""
        p = self.p
        dt = 1.0 / p.tf_hz
        a = math.exp(-dt / p.loc_drift_tau)
        self.drift = a * self.drift + math.sqrt(1 - a * a) * p.loc_drift_xy * self.rng.standard_normal(2)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x = self.x + p.loc_forward_bias * c - p.loc_lateral_bias * s + self.drift[0] \
            + p.loc_noise_xy * self.rng.standard_normal()
        y = self.y + p.loc_forward_bias * s + p.loc_lateral_bias * c + self.drift[1] \
            + p.loc_noise_xy * self.rng.standard_normal()
        yaw = self.yaw + p.loc_noise_yaw * self.rng.standard_normal()
        f = self.loc_fault
        if f and f['t0'] <= SIM.t < f['t1']:
            kind = f['kind']
            if kind == 'freeze':               # 定位卡住：不再更新（時間戳也不更新）
                return None
            if kind == 'jump':                 # 定位跳到錯的位置（重定位 / 對稱地圖認錯）
                x, y, yaw = x + f['dx'], y + f['dy'], yaw + f.get('dyaw', 0.0)
            if kind == 'stuck':                # 位置不動但時間戳照常更新（Cartographer 外插失敗）
                if 'pose' not in f:
                    f['pose'] = (x, y, yaw)
                x, y, yaw = f['pose']
        return x, y, yaw

    def publish_tf(self):
        if not self.tf_enabled:
            return
        pose = self.reported_pose()
        if pose is None:
            return
        x, y, yaw = pose
        tf = M('geometry_msgs/TransformStamped')()
        tf.header.stamp = self.stamp()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.domain.tf[('map', 'base_link')] = tf
        self.last_reported = (x, y, yaw)

    def publish_core(self):
        m = M('vesc_msgs/VescStateStamped')()
        m.header.stamp = self.stamp()
        m.state.speed = float(self.v * self.p.erpm_per_mps * self.p.erpm_sign + 15.0 * self.rng.standard_normal())
        m.state.voltage_input = 15.6
        SIM.publish(self.domain, '/sensors/core', m)

    def publish_scan(self):
        if not self.domain.subs.get('/scan'):
            return
        p = self.p
        lx, ly = self.x + p.laser_x * math.cos(self.yaw), self.y + p.laser_x * math.sin(self.yaw)
        rel = np.linspace(-p.scan_fov / 2, p.scan_fov / 2, p.scan_beams)
        ang = rel + self.yaw
        r = self.world.map.raycast(lx, ly, ang, p.scan_range)
        for other in self.world.cars:
            if other is not self:
                r = np.minimum(r, ray_box(lx, ly, ang, *other.center(), other.yaw, other.p.length, other.p.width))
        r = r + p.scan_noise * self.rng.standard_normal(len(r))
        r[~np.isfinite(r) | (r > p.scan_range)] = np.inf
        m = M('sensor_msgs/LaserScan')()
        m.header.stamp = self.stamp()
        m.header.frame_id = 'laser'
        m.angle_min, m.angle_max = float(rel[0]), float(rel[-1])
        m.angle_increment = float(rel[1] - rel[0])
        m.range_min, m.range_max = 0.02, float(p.scan_range)
        m.ranges = r.astype(np.float32)
        SIM.publish(self.domain, '/scan', m)


# ====================================================================================
# ESP32 + ESP-NOW（照 firmware/micropython/main.py 和 tools/fake_esp_pair.py 的行為）
# ====================================================================================
class Radio:
    def __init__(self, loss=0.02, air_delay=(0.002, 0.006), usb_delay=(0.0005, 0.002), cap=69.0):
        self.loss, self.air_delay, self.usb_delay, self.cap = loss, air_delay, usb_delay, cap
        self.outages = []          # [(t0, t1)]：這段時間無線電完全不通
        self.esps = []
        self.sent = self.lost = 0

    def blocked(self, t):
        return any(a <= t < b for a, b in self.outages)

    def transmit(self, src, raw):
        self.sent += 1
        t = SIM.t + SIM.offset
        for dst in self.esps:
            if dst is src:
                continue
            if self.blocked(t) or SIM.rng.random() < self.loss:
                self.lost += 1
                continue
            SIM.at(t + SIM.rng.uniform(*self.air_delay), dst.on_air, src.mac, raw)


class FakeEsp:
    def __init__(self, radio, mac, P):
        self.radio, self.mac, self.P = radio, mac, P
        self.parser = P.UsbFrameParser()
        self.channel, self.group, self.txp = 1, 7, 60
        self.peer = None
        self.queue = collections.deque()
        self.next_tx = 0.0
        self.tx_ok = self.rx = 0
        self.link = None
        self.powered = True
        radio.esps.append(self)
        SIM.every(1.0, self.heartbeat)

    def usb_out(self, ftype, payload):
        if self.link is not None and self.powered:
            SIM.after(SIM.rng.uniform(*self.radio.usb_delay), self.link._from_esp, self.P.encode_usb(ftype, payload))

    def info(self):
        self.usb_out(self.P.USB_INFO, struct.pack('<6sBBBB6sB', self.mac, self.channel, self.group, 1,
                                                  1 if self.peer else 0, self.peer or bytes(6), self.txp))

    def heartbeat(self):
        self.info()
        self.usb_out(self.P.USB_STATS, struct.pack('<IIII', self.tx_ok, 0, self.rx, 0))

    def usb_in(self, data):
        P = self.P
        for t, p in self.parser.feed(data):
            if t == P.USB_TX and 3 <= len(p) <= P.ESPNOW_MAX:
                self.queue.append(p)
                self._pump()
            elif t == P.USB_CFG and len(p) >= 3:
                self.channel, self.group, self.txp = p[0], p[1], p[2]
                self.info()
            elif t == P.USB_GET_INFO:
                self.info()

    def _pump(self):
        now = SIM.t + SIM.offset
        if not self.queue:
            return
        if now < self.next_tx:
            SIM.at(self.next_tx, self._pump)
            return
        p = self.queue.popleft()
        self.next_tx = now + 1.0 / self.radio.cap      # ESP32（MicroPython）每秒最多轉送這麼多包
        self.tx_ok += 1
        self.radio.transmit(self, p)
        if self.queue:
            SIM.at(self.next_tx, self._pump)

    def on_air(self, src_mac, raw):
        if raw[:2] == b'V2' and raw[2] == self.group:
            self.peer = src_mac
            self.rx += 1
            self.usb_out(self.P.USB_RX, src_mac + struct.pack('<b', -45) + raw)


def make_serial_link(esp, domain, car=None):
    """回傳可以取代 car_v2v.serial_link.SerialLink 的類別（介面相同，接到假的 ESP32）。"""
    P = esp.P

    class SimSerialLink:
        def __init__(self, port='auto', channel=1, group=7, tx_power_qdbm=60,
                     on_frame=None, on_state=None, log=print):
            self.port_req, self.channel, self.group, self.tx_power_qdbm = port, channel, group, tx_power_qdbm
            self.on_frame = on_frame or (lambda t, p: None)
            self.on_state = on_state or (lambda c, port: None)
            self.log = log
            self.port = '/dev/serial/by-id/usb-Espressif_sim'
            self.connected = False
            self.parser = P.UsbFrameParser()
            esp.link = self

        def start(self):
            SIM.after(0.3, self._connect)
            return self

        def _connect(self):
            SIM.cur_domain = domain
            if car is not None:
                car.activate()
            self.connected = True
            self.on_state(True, self.port)
            self.configure()

        def stop(self):
            self.connected = False

        def send(self, ftype, payload=b''):
            if not self.connected:
                return False
            SIM.after(SIM.rng.uniform(*esp.radio.usb_delay), esp.usb_in, P.encode_usb(ftype, payload))
            return True

        def send_radio(self, raw):
            if len(raw) > P.ESPNOW_MAX:
                raise ValueError(f'radio payload > {P.ESPNOW_MAX} bytes')
            return self.send(P.USB_TX, raw)

        def configure(self):
            self.send(P.USB_CFG, bytes([self.channel & 0xFF, self.group & 0xFF, self.tx_power_qdbm & 0xFF]))
            self.send(P.USB_GET_INFO)

        def _from_esp(self, data):
            if not self.connected:
                return
            SIM.cur_domain = domain            # 真的程式裡這是序列埠的背景執行緒
            if car is not None:
                car.activate()
            for ftype, payload in self.parser.feed(data):
                try:
                    self.on_frame(ftype, payload)
                except Exception as e:  # noqa: BLE001  跟 serial_link.py 一樣不讓上層的錯弄掛讀取執行緒
                    self.log(f'處理封包時發生錯誤：{e!r}')
                    SIM.errors.append((SIM.t, 'v2v_bridge(serial thread)', repr(e), ''))

    return SimSerialLink


# ====================================================================================
# 運算時間模型（Jetson 比這台電腦慢；決策有 100 ms 期限，所以要算進去）
# ====================================================================================
class Compute:
    """mode='fixed'：用固定的耗時（可重現）；mode='measured'：實際量到的時間 × scale。"""

    def __init__(self, mode='fixed', scale=3.0, plan_s=0.050, select_s=0.030, jitter=0.25):
        self.mode, self.scale, self.plan_s, self.select_s, self.jitter = mode, scale, plan_s, select_s, jitter
        self.wall = collections.defaultdict(list)

    def cost(self, kind, wall):
        self.wall[kind].append(wall)
        if self.mode == 'measured':
            return min(2.0, wall * self.scale)
        base = self.plan_s if kind == 'plan' else self.select_s
        return base * (1.0 + self.jitter * (2 * SIM.rng.random() - 1))


def make_pool(compute):
    class Future:
        def __init__(self, value, exc, t_done):
            self.value, self.exc, self.t_done = value, exc, t_done

        def done(self):
            return SIM.t + SIM.offset >= self.t_done

        def result(self):
            if self.exc is not None:
                raise self.exc
            return self.value

    class SimPool:
        """取代 ThreadPoolExecutor(max_workers=1)：立刻算，但結果要等「運算時間」過後才拿得到。"""

        def __init__(self, *_, **__):
            pass

        def submit(self, fn, *args, **kw):
            t0 = simros._REAL_PERF()
            value = exc = None
            try:
                value = fn(*args, **kw)
            except Exception as e:  # noqa: BLE001
                exc = e
            cost = compute.cost('select', simros._REAL_PERF() - t0)
            if isinstance(value, tuple) and len(value) == 3 and isinstance(value[2], float):
                value = (value[0], value[1], value[2] + cost)       # select() 回傳的完成時間
            return Future(value, exc, SIM.t + SIM.offset + cost)

        def shutdown(self, *_, **__):
            pass

    return SimPool


def timed(compute, kind, fn):
    def wrapper(*args, **kw):
        t0 = simros._REAL_PERF()
        try:
            return fn(*args, **kw)
        finally:
            SIM.spend(compute.cost(kind, simros._REAL_PERF() - t0))
    return wrapper


# ====================================================================================
# 世界
# ====================================================================================
class World:
    def __init__(self, map_yaml, seed=0, dt=0.002):
        self.map = GridMap(map_yaml)
        self.seed, self.dt = seed, dt
        self.cars = []
        self.radio = Radio()
        self.compute = Compute()
        self.trace = []                  # 每 50 ms 一筆真值
        self.min_pair = float('inf')
        self.min_wall = {}
        self.collisions = []
        SIM.every(dt, self.step)
        SIM.every(0.05, self.sample)

    def add_car(self, name, domain, params, pose):
        car = Car(self, name, domain, params, pose)
        self.cars.append(car)
        self.min_wall[name] = float('inf')
        return car

    def step(self):
        for car in self.cars:
            car.step(self.dt)

    def sample(self):
        row = {'t': SIM.t}
        for car in self.cars:
            wc = car.wall_clearance()
            self.min_wall[car.name] = min(self.min_wall[car.name], wc)
            if wc <= 0.0 and car.odo > 0.05:
                self.collisions.append((SIM.t, f'{car.name} 撞牆'))
            row[car.name] = (car.x, car.y, car.yaw, car.v, car.delta, wc)
        if len(self.cars) == 2:
            d = rect_distance(self.cars[0].corners(), self.cars[1].corners())
            self.min_pair = min(self.min_pair, d)
            row['pair'] = d
            if d <= 0.0:
                self.collisions.append((SIM.t, '兩車相撞'))
        self.trace.append(row)

    def enable(self, domain, topic, period, t_start, t_end=float('inf')):
        """模擬 GUI 的「啟用」按鈕：持續送 Bool(True)。"""
        def fire():
            if t_start <= SIM.t < t_end:
                SIM.publish(domain, topic, M('std_msgs/Bool')(data=True))
        SIM.every(period, fire, domain=domain)
