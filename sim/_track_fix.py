"""追蹤誤差修正的實驗版（monkeypatch，不改車上的檔案）。_track_mapgrid.py 在每個行程裡呼叫 install(features)。

features（逗號分隔）：
    steer   rollout 用實際的轉向對應（舵機中位 trim + 橋接器端點 -> 左右的增益和最大角）
    lag     rollout 的 Pure Pursuit 指令多一個控制週期的延遲 + 舵機一階延遲（跟 SteeringEstimator 同一個 tau）
    kmax    LaneMap 的曲率上限分左右（右轉用右邊的最大角）
    brake   rollout 的加減速用實車的量級（煞車 BRAKE m/s²），不是核心參數的 9.51 m/s²
    stoppath 要停車時，附的路徑從幾條候選裡挑「照它煞停的 rollout」最安全的
"""
BRAKE = 3.5
import math
import os

FEATURES = set()


def servo_center():
    import twocar
    path = os.path.join(twocar.EGO_ROOT, 'calibration', 'servo_trim.yaml')
    try:
        import yaml
        return float(yaml.safe_load(open(path, encoding='utf-8'))['servo_center'])
    except Exception:  # noqa: BLE001
        return 0.5


class SteerMap:
    """演算法的轉角指令（左正）-> 前輪實際角度。

    drive_to_vesc_bridge：指令 / max_steering 的比例乘上「中位到端點」的舵機行程（左右各自）；
    舵機本身：中位兩側每 span 個舵機單位 = steer_max 弧度（線性），機構最大 steer_max。
    """

    def __init__(self, center=0.5, left_end=0.15, right_end=0.85, bridge_max=0.42, span=0.35, steer_max=0.42):
        self.gain_left = (center - left_end) / span          # 左轉（演算法正）
        self.gain_right = (right_end - center) / span        # 右轉（演算法負）
        self.max_left = min(steer_max, bridge_max * self.gain_left)
        self.max_right = min(steer_max, bridge_max * self.gain_right)

    def __call__(self, a):
        return min(self.max_left, a * self.gain_left) if a >= 0 else max(-self.max_right, a * self.gain_right)


def make_pp(base_cls, steer_map, delay, tau, period=0.05):
    class TrackingPP(base_cls):
        """預測用 Pure Pursuit：指令 -> 延遲 delay 個控制週期 -> 轉向對應 -> 一階延遲 tau。"""

        def __init__(self, *args, held=0.0, angle=0.0, **kw):
            super().__init__(*args, **kw)
            self.hist = [float(held)] * (int(delay) + 1)
            self.y = float(angle)
            self.alpha = 1.0 - math.exp(-period / tau) if tau > 0 else 1.0

        def plan(self, pose, lookahead=None):
            action, info = super().plan(pose, lookahead)
            self.hist = [float(action[0])] + self.hist[:-1]
            u = steer_map(self.hist[-1]) if steer_map else self.hist[-1]
            self.y += (u - self.y) * self.alpha
            action = action.copy()
            action[0] = self.y
            return action, info
    return TrackingPP


def patch_decision(m):
    """decision_node：lane_select 換成考慮實際轉向的版本。"""
    import numpy as np
    OD = m.OD
    smap = SteerMap(servo_center()) if 'steer' in FEATURES else None
    f = smap or (lambda a: a)
    lag = 'lag' in FEATURES
    PP = make_pp(m.RearAxlePP, smap, 1 if lag else 0, 0.06 if lag else 0.0)
    Time, Duration, TargetPath, Point = m.Time, m.Duration, m.TargetPath, m.Point
    monotonic = m.monotonic

    def lane_select(selector, state, ctx):
        steer, v = state.steering, state.ego
        model, config = ctx['model'], ctx['config']
        if 'brake' in FEATURES:
            # pid()：加速 kp = 10 a_max / v_max、煞車 kp = 10 a_max / -v_min，上限 a_max
            # -> 加減速都 kp 8（時間常數 0.125 s）、上限 BRAKE
            model = dict(model, a_max=BRAKE, v_max=10 * BRAKE / 8.0, v_min=-10 * BRAKE / 8.0)
        angle = f(steer.measured_angle_rad)

        def make_rollout(wall_clearance):
            return OD.SingleTrackRollout(
                ctx['controller'], ctx['ego_body'], ctx['occupancy'], params=model, timestep=model['timestep'],
                steer_ticks=5, pair_clearance=.05, wall_clearance=wall_clearance,
                physics_tick=steer.phase_ticks,
                state=[v.pose.x, v.pose.y, angle, v.speed_mps / math.cos(state.slip_angle_rad),
                       v.pose.theta, state.yaw_rate_radps, state.slip_angle_rad],
                steer_buffer=[f(a) for a in steer.delay_buffer_rad])
        rollout = make_rollout(ctx['wall_clearance'])
        lookahead = config.pp_lookahead_m
        o = state.opponent
        rate = max(0.0, o.speed_mps * math.cos(o.e_psi_rad) / o.jacobian)
        wheelbase = model['lf'] + model['lr']
        max_steer = min(model['s_max'], -model['s_min'])
        predicted = {}

        def lead_prediction(steps):
            if steps not in predicted:
                times = np.arange(steps + 1) * 0.05
                s = o.s_m + rate * times
                xy, tangent, heading, _ = ctx['sample'](s)
                normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
                line = selector.lanes._at(selector.line, s)
                d = line + (o.d_m - line[0])
                poses = np.column_stack((xy + d[:, None] * normal,
                                         heading + o.e_psi_rad * np.maximum(1.0 - times / 0.3, 0.0)))
                poses[0] = (o.pose.x, o.pose.y, o.pose.theta)
                predicted[steps] = times, [ctx['lead_body'].centres(pose) for pose in poses]
            return predicted[steps]

        def evaluate(xy, speed, relaxed=False):
            arc = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
            top = max(selector.cruise_speed, v.speed_mps, speed)
            times, lead_centres = lead_prediction(max(1, int(min(2.0, (arc - 0.3 - lookahead - 0.15) / top) / 0.05)))
            pp = PP(xy, config.speed_mps, lookahead, wheelbase, max_steer, ctx['center_offset'],
                    held=steer.held_command_rad, angle=angle)
            check = make_rollout(0.0) if relaxed else rollout
            return check(pp, speed, lead_centres, rate, times, held_steering=f(steer.held_command_rad))

        now = OD.stamp_ns(state.header.stamp) / 1e9
        ego = dict(s=v.s_m, d=v.d_m, e_psi=v.e_psi_rad, jacobian=v.jacobian, speed=v.speed_mps, time=now)
        lead = dict(s=o.s_m, d=o.d_m, speed=o.speed_mps, gap=state.delta_s_unwrapped_m)
        result = selector(ego, lead, evaluate)
        target = TargetPath(header=state.header, state_id=state.state_id, plan_id=state.state_id,
                            geometry_id=state.geometry_id, reason=result['mode'],
                            valid_until=(Time.from_msg(state.header.stamp)
                                         + Duration(seconds=OD.MAX_PLAN_AGE)).to_msg())
        if result['xy'] is not None and result['speed'] <= 0:
            target.mode = TargetPath.STOP
            target.points = [Point(x=float(x), y=float(y)) for x, y in result['xy']]
        elif result['xy'] is not None:
            target.mode = m.MODE_IDS[result['mode']]
            target.target_speed_mps = result['speed']
            target.candidate_id = result['candidate_id']
            target.points = [Point(x=float(x), y=float(y)) for x, y in result['xy']]
        info = dict(result['info'], mode=result['mode'], speed=round(result['speed'], 2),
                    ego_s=round(v.s_m, 2), ego_d=round(v.d_m, 3), ego_v=round(v.speed_mps, 2),
                    lead_s=round(o.s_m, 2), lead_d=round(o.d_m, 3), lead_v=round(o.speed_mps, 2),
                    passes=selector.completed_passes, aborts=selector.aborted_passes,
                    last_abort=selector.last_abort)
        return selector, target, info, monotonic()
    m.lane_select = lane_select



def patch_strategy(m):
    import numpy as np
    if 'kmax' in FEATURES:
        smap = SteerMap(servo_center())
        LM = m.LaneMap
        orig_init = LM.__init__

        def init(self, *a, **kw):
            kw['kappa_max'] = 1e9
            orig_init(self, *a, **kw)
            L = 0.33
            kl, kr = 0.9 * math.tan(smap.max_left) / L, 0.9 * math.tan(smap.max_right) / L
            k = np.abs(self.kappa)
            kmax = np.where(self.kappa > 0, kl, kr)
            inner = np.where(k >= kmax, 0.0, (1.0 - k / kmax) / np.maximum(k, 1e-6))
            for side in (1, -1):
                inside = side * self.kappa > 0
                self.raw[side] = np.where(inside, np.minimum(self.raw[side], inner), self.raw[side])
            self.room = {side: m.reachable(r, self.ds, 0.1) for side, r in self.raw.items()}
        LM.__init__ = init
    if 'stoppath' not in FEATURES:
        return
    LS = m.LaneSelector
    orig = LS.__call__

    def call(self, ego, lead, evaluate):
        anchor = self.anchor
        out = orig(self, ego, lead, evaluate)
        if out['speed'] > 0 or out['xy'] is None:
            return out
        s, d = ego['s'], ego['d']
        saved = self.anchor
        self.anchor = anchor
        cands = [out['xy'], self.route('ref', s, d)[0]]
        side = out['info'].get('side') or (anchor[1] if anchor and anchor[1] else None)
        if side:
            reach = self.pass_top / self.cruise_speed
            cands.append(self.route('pass', s, d, side, self.offset, reach)[0])
            cands.append(self.route('wide', s, d, side, 0.0, reach)[0])
        self.anchor = saved
        best, key = None, None
        for k, xy in enumerate(cands):
            r = evaluate(xy, 0.0)
            score = (bool(r['safe']), r.get('first_rejection_s') or 9.0, min(r.get('min_pair_clearance_m', 9.0), 9.0), -k)
            if key is None or score > key:
                best, key = xy, score
        out['xy'] = best
        out['info']['stop_path'] = [round(float(x), 2) for x in key[:3]]
        return out
    LS.__call__ = call


def install(features):
    FEATURES.clear()
    FEATURES.update(x for x in features.split(',') if x)
    if not FEATURES:
        return
    import twocar
    orig_launch = twocar.Scenario.launch

    def launch(self):
        self.ego_code.patches['car_overtake.decision_node'] = patch_decision
        self.ego_code.patches['car_overtake.strategy'] = patch_strategy
        extra = globals().get('EXTRA_PATCHES') or {}
        for k, fn in extra.items():
            self.ego_code.patches[k] = fn
        orig_launch(self)
    twocar.Scenario.launch = launch
