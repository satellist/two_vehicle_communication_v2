"""雙車場景：用兩台車各自真正的 launch 檔啟動全部節點，接到模擬世界。

    前車（chanky）：car_v2v/v2v.launch.py + car_lead/lead.launch.py
    後車（yahboom）：car_v2v/v2v.launch.py + car_control drive_to_vesc_bridge + car_overtake/overtake.launch.py
"""
import collections
import json
import math
import os
import tempfile

import numpy as np

import simros
import world as W
from simros import SIM

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LEAD_WS = os.path.join(ROOT, 'chanky_20261210', '20261210_f1_oldcar')
EGO_ROOT = os.path.join(ROOT, 'yahboom_20261210', '20261210_car')
# 後車的轉向中位（calibration/servo_trim.yaml）：車上的程式要讀到跟模擬車體同一個值，
# 不然模擬裡的車會「指令 0 時輪子是歪的」（以前就是這樣：程式讀到 0.5、車體用 0.55）
os.environ.setdefault('CAR_CALIB_DIR', os.path.join(EGO_ROOT, 'calibration'))
EGO_WS = os.path.join(EGO_ROOT, 'f1tenth-main')
MAP_NAME = 'map_20261210_1737'

DEFAULTS = dict(
    seed=1,
    duration=60.0,
    # 物理世界的牆：用超車地圖資產裡清理過的那張（建圖時留在賽道中間的單格雜點 / 未知格已經填掉；
    # 原始的 Cartographer 圖在賽道中間有孤立的未知格，不是真的障礙）
    map_yaml=os.path.join(EGO_ROOT, 'map', 'overtake_maps', MAP_NAME + '_cw_smooth', 'v1',
                          MAP_NAME + '_cw_smooth.yaml'),
    pbstream=os.path.join(EGO_ROOT, 'map', MAP_NAME + '.pbstream'),
    centerline=os.path.join(EGO_ROOT, 'map', MAP_NAME + '_centerline.csv'),
    lead_pbstream=None, lead_centerline=None,       # None = 跟後車同一份（正常情況）
    overtake_map_id=MAP_NAME + '_cw_smooth',
    lead_line='auto',                               # 前車 Pure Pursuit 的路線：auto（有超車參考線就用）/ center
    # 換地圖：map_id = <maps_root>/<map_id>/<bundle_id> 的超車地圖資產。給了就自動帶出上面的 map_yaml / pbstream /
    # centerline / overtake_map_id（見 map_files()；明確給的參數優先）。None = 上面這張預設地圖
    map_id=None, maps_root=None, bundle_id='v1',
    lead_s0=2.0, gap0=1.6,                          # 前車起點（沿中心線 m）、後車在它後面幾公尺
    t_enable_lead=2.0, t_enable_ego=4.0,
    lead_args={}, ego_args={}, lead_v2v_args={}, ego_v2v_args={},
    lead_car={}, ego_car={},                        # CarParams 的覆寫
    radio=dict(loss=0.02), outages=[],
    compute=dict(mode='fixed'),
    lead_fault=None, ego_fault=None,                # 定位故障注入
    echo='warn',
)

MODES = {0: 'STOP', 1: 'CRUISE', 2: 'FOLLOW', 3: 'PASS', 4: 'RETURN', 5: 'PACE'}


class Polyline:
    """量測用的中心線（跟被測程式無關的獨立實作）。"""

    def __init__(self, xy):
        xy = np.asarray(xy, float)
        if np.hypot(*(xy[0] - xy[-1])) < 1e-6:
            xy = xy[:-1]
        self.p0, self.p1 = xy, np.roll(xy, -1, axis=0)
        self.seg = self.p1 - self.p0
        self.len = np.hypot(self.seg[:, 0], self.seg[:, 1])
        self.s0 = np.r_[0.0, np.cumsum(self.len)[:-1]]
        self.L = float(self.len.sum())

    @classmethod
    def from_csv(cls, path):
        rows = []
        with open(path, encoding='utf-8') as f:
            for line in f:
                parts = line.strip().split(',')
                try:
                    rows.append((float(parts[0]), float(parts[1])))
                except (ValueError, IndexError):
                    continue
        return cls(rows)

    def at(self, s):
        s %= self.L
        i = int(np.searchsorted(self.s0, s, side='right') - 1)
        t = (s - self.s0[i]) / self.len[i]
        x, y = self.p0[i] + t * self.seg[i]
        return float(x), float(y), math.atan2(self.seg[i, 1], self.seg[i, 0])

    def project(self, x, y):
        t = np.clip(((x - self.p0[:, 0]) * self.seg[:, 0] + (y - self.p0[:, 1]) * self.seg[:, 1]) / self.len**2, 0, 1)
        q = self.p0 + t[:, None] * self.seg
        d2 = (x - q[:, 0])**2 + (y - q[:, 1])**2
        k = int(np.argmin(d2))
        cross = self.seg[k, 0] * (y - q[k, 1]) - self.seg[k, 1] * (x - q[k, 0])
        return float(self.s0[k] + t[k] * self.len[k]), math.copysign(math.sqrt(d2[k]), cross)


class _Any:
    def __eq__(self, other):
        return True

    def __ne__(self, other):
        return False


_ANY = _Any()
_installed = False


def install():
    global _installed
    if not _installed:
        simros.install([('overtaking_msgs', os.path.join(EGO_WS, 'src', 'overtaking_msgs', 'msg'))])
        _installed = True


def _read_xy(path, columns=('x', 'y')):
    import csv
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.reader(f))
    head = [h.strip() for h in rows[0]]
    if columns[0] in head:
        i, j = head.index(columns[0]), head.index(columns[1])
        rows = rows[1:]
    else:
        i, j = 0, 1
    out = []
    for r in rows:
        try:
            out.append((float(r[i]), float(r[j])))
        except (ValueError, IndexError):
            continue
    return np.array(out)


def same_direction(csv_path, bundle):
    """中心線 CSV 的行駛方向跟超車資產的參考線一樣嗎（獨立實作，不用被測程式）。"""
    ref = _read_xy(os.path.join(bundle, 'geometry', 'centerline.csv'), ('x_m', 'y_m'))
    line = Polyline(_read_xy(csv_path))
    score = 0.0
    for k in range(0, len(ref), max(1, len(ref) // 40)):
        p, q = ref[k], ref[(k + 1) % len(ref)]
        s0 = line.project(*p)[0]
        s1 = line.project(*q)[0]
        score += 1.0 if (s1 - s0 + line.L / 2) % line.L - line.L / 2 > 0 else -1.0
    return score > 0


def map_files(map_id, maps_root=None, bundle_id='v1'):
    """超車地圖資產 <maps_root>/<map_id>/<bundle_id> 對應的場景參數。

    跟車上一樣的資料夾結構：maps_root 的上一層放 <地圖>.pbstream 和 <地圖>_centerline*.csv，
    <地圖> 是檔名為 map_id 開頭的 .pbstream 裡最長的那個（map_x_cw_smooth -> map_x）。
    中心線有好幾條（_centerline.csv / _centerline_reversed.csv）時，用行駛方向跟資產參考線一樣的那一條
    （兩台車的 car_v2v、前車的 Pure Pursuit 都用它；前車的固定路線是它旁邊的 *_overtake.csv）。
    牆 = 資產裡清理過的地圖。
    """
    root = os.path.abspath(maps_root or os.path.join(EGO_ROOT, 'map', 'overtake_maps'))
    bundle = os.path.join(root, map_id, bundle_id)
    with open(os.path.join(bundle, 'bundle.json'), encoding='utf-8') as f:
        manifest = json.load(f)
    map_dir = os.path.dirname(root)
    stems = [f[:-len('.pbstream')] for f in os.listdir(map_dir) if f.endswith('.pbstream')]
    stems = [s for s in stems if map_id == s or map_id.startswith(s + '_')]
    if not stems:
        raise FileNotFoundError(f'{map_dir} 裡沒有對應 {map_id} 的 .pbstream')
    stem = max(stems, key=len)
    lines = [os.path.join(map_dir, stem + suffix) for suffix in ('_centerline.csv', '_centerline_reversed.csv')]
    lines = [p for p in lines if os.path.isfile(p)]
    match = [p for p in lines if same_direction(p, bundle)]
    if not match:
        raise FileNotFoundError(f'{map_dir} 裡找不到跟 {map_id} 同方向的 {stem}_centerline*.csv')
    return dict(map_yaml=os.path.join(bundle, manifest['map_yaml']), pbstream=os.path.join(map_dir, stem + '.pbstream'),
                centerline=match[0], overtake_map_id=map_id, maps_root=root, bundle_id=bundle_id)


class Scenario:
    def __init__(self, **overrides):
        unknown = set(overrides) - set(DEFAULTS)
        if unknown:
            raise KeyError(f'不認得的場景參數：{sorted(unknown)}')
        derived = {}
        if overrides.get('map_id'):
            derived = map_files(overrides['map_id'], overrides.get('maps_root'), overrides.get('bundle_id', 'v1'))
        self.cfg = cfg = {**DEFAULTS, **derived, **overrides}
        install()
        SIM.reset(cfg['seed'])
        SIM.echo = cfg['echo']
        self.tmp = tempfile.mkdtemp(prefix='v2vsim_')
        os.environ.setdefault('NUMBA_CACHE_DIR', os.path.join(os.path.expanduser('~'), '.cache', 'numba_overtake'))

        # 兩台車：各自的 ROS domain、不同步的時鐘
        self.dom_lead = SIM.domain('lead', ros_epoch=1.7e9, mono_epoch=4000.0)
        self.dom_ego = SIM.domain('ego', ros_epoch=1.7e9 + 37.412, mono_epoch=9000.0)
        self.lead_code = simros.make_car('lead', os.path.join(LEAD_WS, 'src'), self.dom_lead, {'CAR_WS': LEAD_WS})
        self.ego_code = simros.make_car('ego', os.path.join(EGO_WS, 'src'), self.dom_ego, {'CAR_WS': EGO_WS})

        self.world = world = W.World(cfg['map_yaml'], seed=cfg['seed'])
        world.radio = W.Radio(**cfg['radio'])
        world.radio.outages = list(cfg['outages'])
        world.compute = W.Compute(**cfg['compute'])

        self.center = Polyline.from_csv(cfg['centerline'])
        lead_p = W.CarParams(erpm_per_mps=4614.0, laser_x=0.11, **cfg['lead_car'])
        ego_p = W.CarParams(servo_center=self._ego_servo_center(), **cfg['ego_car'])
        self.lead = world.add_car('lead', self.dom_lead, lead_p, self._pose(cfg['lead_s0'], lead_p))
        self.ego = world.add_car('ego', self.dom_ego, ego_p, self._pose(cfg['lead_s0'] - cfg['gap0'], ego_p))
        if cfg['lead_fault']:
            self.lead.loc_fault = dict(cfg['lead_fault'])
        if cfg['ego_fault']:
            self.ego.loc_fault = dict(cfg['ego_fault'])

        # ESP32：兩顆的 MAC 用實機那兩顆
        self._wire_radio(self.lead_code, bytes.fromhex('20D5C20F042C'))
        self._wire_radio(self.ego_code, bytes.fromhex('20D5C20EFE98'))
        self.ego_code.patches['overtaking_ros2.overtaking_decision'] = \
            lambda m: setattr(m, 'ThreadPoolExecutor', W.make_pool(world.compute))
        self.ego_code.patches['overtaking_ros2.path_generation'] = \
            lambda m: setattr(m, 'make_plan', W.timed(world.compute, 'plan', m.make_plan))

        # 地圖資產的 source_fingerprint 是把樣條、浮點陣列逐位元雜湊：車上（Jetson 的 numpy/scipy）算得出
        # 跟建資產時一樣的值，換一台電腦、換函式庫版本，末位元就不同。模擬裡只略過這一項比對，
        # 其餘檢查（檔案 SHA、geometry_id、domain 的 npz 雜湊、安全邊界）照常執行。
        self.ego_code.patches['f1tenth_overtaking_core.overtaking.millimetre_domain'] = \
            lambda m: setattr(m, 'source_fingerprint', lambda geometry: _ANY)

        self.decisions = []      # 每一輪決策的內部結果（候選路徑為什麼被拒絕），只供分析，不影響被測程式
        self.ego_code.patches['f1tenth_overtaking_core.overtaking.two_car_decision'] = self._spy_selector

        self.rec = collections.defaultdict(list)
        self._tap(self.dom_ego, '/overtaking/target_path',
                  lambda m: (MODES.get(m.mode, m.mode), m.reason, m.candidate_id, round(m.target_speed_mps, 3)))
        self._tap(self.dom_ego, '/overtake/status', lambda m: json.loads(m.data))
        self._tap(self.dom_lead, '/lead/status', lambda m: json.loads(m.data))
        self._tap(self.dom_ego, '/v2v/link', lambda m: json.loads(m.data))
        self._tap(self.dom_lead, '/v2v/link', lambda m: json.loads(m.data))
        self._tap(self.dom_ego, '/drive', lambda m: (m.drive.speed, m.drive.steering_angle))
        self._tap(self.dom_ego, '/overtake/opponent_check', lambda m: json.loads(m.data))
        self._tap(self.dom_ego, '/overtake/decision', lambda m: json.loads(m.data))
        self.paths = []       # (t, 選中的路徑點)，畫圖用
        self.dom_ego.taps['/overtaking/target_path'].append(
            lambda m: self.paths.append((SIM.t, [(p.x, p.y) for p in m.points])) if m.points else None)

        self.launch()
        world.enable(self.dom_lead, '/lead/enable', 0.1, cfg['t_enable_lead'])
        world.enable(self.dom_ego, '/overtake/enable', 0.2, cfg['t_enable_ego'])

    # ---- 建置 ----
    def _ego_servo_center(self):
        path = os.path.join(EGO_ROOT, 'calibration', 'servo_trim.yaml')
        try:
            import yaml
            with open(path, encoding='utf-8') as f:
                return float(yaml.safe_load(f)['servo_center'])
        except Exception:  # noqa: BLE001
            return 0.5

    def _pose(self, s, params):
        x, y, yaw = self.center.at(s)
        return x, y, yaw

    def _wire_radio(self, code, mac):
        with code:
            import car_v2v.protocol as P
        esp = W.FakeEsp(self.world.radio, mac, P)
        code.patches['car_v2v.bridge_node'] = \
            lambda m: setattr(m, 'SerialLink', W.make_serial_link(esp, code.domain, code))

    def _spy_selector(self, module):
        original = module.OvertakingSelector.__call__
        log = self.decisions

        def call(selector, plan_event, ego, lead, **kw):
            out = original(selector, plan_event, ego, lead, **kw)
            log.append(dict(
                t=round(SIM.t, 3), mode=out['selection_reason'], cid=out['selected_candidate_id'],
                v=round(out['target_speed_mps'], 3), gap=round(lead['delta_s_unwrapped_m'], 3),
                side=selector.side, ego_s=round(ego['frenet']['s_wrapped'], 3), ego_d=round(ego['frenet']['d'], 3),
                ego_v=round(ego['speed_mps'], 3), lead_d=round(lead['frenet']['d'], 3),
                lead_v=round(lead['speed_mps'], 3),
                paths={p['candidate_id']: (round(p['target_d_m'], 3), p['sampled_valid'],
                                           p.get('footprint_sampled_valid'), p['reason'])
                       for p in plan_event['paths']},
                options=[(o['candidate_id'], round(o['target_speed_mps'], 2), o['safe'], o.get('reason'),
                          o.get('first_rejection_s'), round(o.get('min_pair_clearance_m', float('nan')), 3),
                          round(o.get('relative_s_progress_m', float('nan')), 3)) for o in out['costs']['options']]))
            return out
        module.OvertakingSelector.__call__ = call

    def _tap(self, domain, topic, fn):
        domain.taps[topic].append(lambda m: self.rec[f'{domain.name}{topic}'].append((SIM.t, fn(m))))

    def launch(self):
        cfg = self.cfg
        rx = os.path.join(self.tmp, 'rx')
        lead_cl = cfg['lead_centerline'] or cfg['centerline']
        lead_pb = cfg['lead_pbstream'] or cfg['pbstream']
        self.lead_code.launch('car_v2v', 'v2v.launch.py', dict(
            centerline_csv=lead_cl, map_file=lead_pb, speed_to_erpm_gain='4614.0',
            map_rx_dir=rx + '_lead', **cfg['lead_v2v_args']))
        # 實車上參考線是後車啟動超車程式時匯出、再用「傳地圖」送到前車；模擬裡直接先匯出好
        ego_args = dict(maps_root=cfg['maps_root'] or os.path.join(EGO_ROOT, 'map', 'overtake_maps'),
                        map_id=cfg['overtake_map_id'], bundle_id=cfg['bundle_id'])
        ego_args.update(cfg['ego_args'])
        with self.ego_code:
            from car_overtake.refline import export_for_map
            export_for_map(ego_args['maps_root'], ego_args['map_id'], ego_args['bundle_id'],
                           float(ego_args.get('pair_clearance', 0.12)), float(ego_args.get('lead_bay', 0.25)),
                           {k: float(ego_args.get(k, 0.0)) for k in
                            ('ego_length', 'ego_width', 'lead_length', 'lead_width')})
        self.lead_code.launch('car_lead', 'lead.launch.py', dict(
            centerline_csv=lead_cl, speed_to_erpm_gain='4614.0', waypoint_csv=cfg['lead_line'],
            **cfg['lead_args']))

        self.ego_code.launch('car_v2v', 'v2v.launch.py', dict(
            centerline_csv=cfg['centerline'], map_file=cfg['pbstream'], map_rx_dir=rx + '_ego',
            **cfg['ego_v2v_args']))
        self.ego_code.spawn('car_control', 'drive_to_vesc_bridge')
        self.ego_code.launch('car_overtake', 'overtake.launch.py', ego_args)

    # ---- 執行 ----
    def run(self, duration=None):
        duration = duration or self.cfg['duration']
        ref = self.center
        prog = {}
        last = {}
        self.progress = []
        step = 0.05
        t = SIM.t
        end = t + duration
        while t < end - 1e-9:
            t = min(end, t + step)
            SIM.run_until(t)
            row = [t]
            for car in (self.lead, self.ego):
                s, d = ref.project(*car.center())
                if car.name in last:
                    ds = (s - last[car.name] + ref.L / 2) % ref.L - ref.L / 2
                    prog[car.name] += ds
                else:
                    prog[car.name] = s
                last[car.name] = s
                row += [prog[car.name], d]
            self.progress.append(row)
        return self.result()

    def result(self):
        w = self.world
        P = np.array(self.progress)
        rel = P[:, 3] - P[:, 1]                      # 後車領先前車幾公尺（負 = 在後面）
        L = self.center.L
        ahead = 1.0                                  # 超到前方 1 m 以上才算完成
        passes, pass_times = 0, []
        base = math.floor((rel[0] + L / 2) / L) * L  # 起跑時在哪一圈
        for t, r in zip(P[:, 0], rel):
            while r >= base + passes * L + ahead:
                passes += 1
                pass_times.append(round(float(t), 2))
        modes = collections.Counter(m[1][0] for m in self.rec['ego/overtaking/target_path'] if m[0] > 8.0)
        reasons = collections.Counter(m[1][1] for m in self.rec['ego/overtaking/target_path']
                                      if m[0] > 8.0 and m[1][0] == 'STOP')
        blocked = collections.Counter(s[1]['blocked'] for s in self.rec['ego/overtake/status']
                                      if s[0] > 8.0 and s[1].get('enabled'))
        lead_modes = collections.Counter(s[1]['mode'] for s in self.rec['lead/lead/status'] if s[0] > 8.0)
        coll = sorted({c[1] for c in w.collisions})
        first_coll = min((c[0] for c in w.collisions), default=None)
        fatal = [(round(t, 2), n, e) for t, n, e, _ in SIM.errors]
        return dict(
            passes=passes, pass_times=pass_times,
            collisions=coll, first_collision_t=first_coll,
            min_pair_m=round(w.min_pair, 3),
            min_wall_m={k: round(v, 3) for k, v in w.min_wall.items()},
            ego_dist_m=round(self.ego.odo, 2), lead_dist_m=round(self.lead.odo, 2),
            ego_d_max=round(float(np.abs(P[:, 4]).max()), 3), lead_d_max=round(float(np.abs(P[:, 2]).max()), 3),
            final_rel_m=round(float(rel[-1]), 2),
            modes=dict(modes), stop_reasons=dict(reasons.most_common(6)),
            ego_blocked=dict(blocked.most_common(5)), lead_modes=dict(lead_modes),
            radio=dict(sent=w.radio.sent, lost=w.radio.lost),
            node_errors=fatal,
            compute_wall_ms={k: round(1000 * float(np.median(v)), 1) for k, v in w.compute.wall.items()},
        )
