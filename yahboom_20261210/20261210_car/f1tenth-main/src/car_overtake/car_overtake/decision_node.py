"""超車決策節點。兩種策略（overtake.launch.py 的 strategy:=lane / stock）：

    lane（預設）  LaneDecision：車道版策略（strategy.py）。不需要 path_generation 節點，
                  決策算完馬上發布（不用等下一個 0.1 秒週期）。原版在這張地圖會卡住的原因見 strategy.py 開頭。
    stock         TunableDecision：overtaking_ros2 原版的五條候選路徑 + OvertakingSelector，
                  只把 MAX_PLAN_AGE、車身間距、車身尺寸改成參數（要搭配 path_generation 節點）。

以下是 TunableDecision 原本的說明：
overtaking_decision（可調路徑有效期版）：overtaking_ros2 的 OvertakingDecision，只把 MAX_PLAN_AGE 改成參數。

原版寫死 0.25 s：決策選出的路徑在「狀態時間 + 0.25 s」後過期。狀態送到決策時已經 ~40-60 ms 舊，
只要連續一輪沒算完（no_timely_plan），Pure Pursuit 手上的路徑就過期、輸出零速，車子一頓一頓。
每條路徑在選擇時都做過 2 s 的單車模型 rollout 與碰撞檢查，沿用到 0.35 s 仍在驗證過的範圍內。
參數 max_plan_age（秒），launch 預設 0.35；設回 0.25 = 原版行為。
"""
import json
import math
from copy import copy
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from overtaking_msgs.msg import TargetPath
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from std_msgs.msg import String

import overtaking_ros2.overtaking_decision as OD
from f1tenth_overtaking_core.collision.discs import ThreeDiscBody
from f1tenth_overtaking_core.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_overtaking_core.overtaking.rollout import SingleTrackRollout as _Rollout
from f1tenth_overtaking_core.tracking import OpenCandidatePP

from . import fast_sampling
from .refline import describe
from .steering import SteerMap, SteerResponse
from .strategy import LANE_INSET, LaneMap, LaneSelector, speed_advice


class TunableDecision(OD.OvertakingDecision):
    def __init__(self):
        super().__init__()
        self.declare_parameter('max_plan_age', OD.MAX_PLAN_AGE)
        age = float(self.get_parameter('max_plan_age').value)
        if not 0.1 <= age <= 0.5:
            raise ValueError('max_plan_age 必須在 0.1 ~ 0.5 秒')
        OD.MAX_PLAN_AGE = age          # select() 在背景執行緒讀這個模組常數
        self.get_logger().info(f'路徑有效期 max_plan_age = {age:.2f} s')
        # 兩車車身之間要保留的距離。原版寫死 0.05 m（模擬用）；實車有定位誤差、追蹤誤差、
        # 對方位置延遲，所以做成參數。
        self.declare_parameter('pair_clearance', 0.05)
        self.pair_clearance = float(self.get_parameter('pair_clearance').value)
        if not 0.0 <= self.pair_clearance <= 0.5:
            raise ValueError('pair_clearance 必須在 0 ~ 0.5 m')
        # 兩台車各自的車身尺寸。原版兩台都用地圖資產裡的同一組（0.51 x 0.27 m）。0 = 沿用資產的值。
        self.sizes = {}
        for name in ('ego_length', 'ego_width', 'lead_length', 'lead_width'):
            self.declare_parameter(name, 0.0)
            value = float(self.get_parameter(name).value)
            if value and not 0.1 <= value <= 1.0:
                raise ValueError(f'{name} 必須在 0.1 ~ 1.0 m（0 = 用地圖資產的值）')
            self.sizes[name] = value
        self.rollout_clearance = self.pair_clearance
        node = self

        class Rollout(_Rollout):       # select() 每一輪都用寫死的 0.05 建一個，這裡換掉
            def __init__(self, *args, **kwargs):
                kwargs['pair_clearance'] = node.rollout_clearance
                super().__init__(*args, **kwargs)
        OD.SingleTrackRollout = Rollout
        self.get_logger().info(f'兩車車身間距 pair_clearance = {self.pair_clearance:.2f} m')
        if getattr(self, 'geometry', None) is not None:
            self.apply_bodies()

    def receive_map(self, msg):
        super().receive_map(msg)
        if self.geometry is not None and hasattr(self, 'sizes'):
            self.apply_bodies()

    def apply_bodies(self):
        """自車、前車用各自的車身（三個圓盤）；原版兩台共用一個。

        rollout 的車距 = 圓心距 - 2 * 自車半徑，selector 的並排門檻 = 2 * 前車半徑 + 間距，
        所以兩邊的間距各補上半徑差，讓實際門檻都是「自車半徑 + 前車半徑 + pair_clearance + 0.04」。
        """
        base = self.body                # 資產的車身（super().receive_map 剛建的）
        size = lambda name, default: self.sizes[name] or default   # noqa: E731
        ego = ThreeDiscBody(size('ego_length', base.length), size('ego_width', base.width))
        lead = ThreeDiscBody(size('lead_length', base.length), size('lead_width', base.width))
        self.body = ego                 # select() 把它交給 rollout：自車的車身（撞牆、撞車都用它）
        self.selector.body = lead       # selector 只用它算前車的圓盤位置
        self.rollout_clearance = self.pair_clearance + (lead.radius - ego.radius)
        self.selector.pair_margin = self.pair_clearance + .04 + (ego.radius - lead.radius)
        self.get_logger().info(
            f'車身：自車 {ego.length:.2f} x {ego.width:.2f} m，前車 {lead.length:.2f} x {lead.width:.2f} m；'
            f'並排時兩車中心至少相距 {ego.radius + lead.radius + self.pair_clearance + .04:.2f} m')


class RearAxlePP(OpenCandidatePP):
    """預測用的 Pure Pursuit：跟實車一樣用後輪軸（base_link）當追蹤點，輸出「前輪實際會轉到的角度」。

    原版 rollout 把「車身中心」直接丟給 Pure Pursuit，但實車的 Pure Pursuit（car_control，target_path 模式）
    是用 TF 的 base_link = 後輪軸，兩個追蹤點差了 ego_center_offset（0.17 m）。
    結果是預測的軌跡在彎道比實際偏內側約 5 cm：預測說不會碰牆的路徑，實際開起來會往外偏，
    下一輪所有路徑都被判定太靠牆，車子就停住。這裡把預測改成跟實車一致。

    另外核心 rollout 的轉向模型只有 20 ms 延遲 + 3.2 rad/s 速率上限，而且假設「指令 = 實際轉角」。實際上：
        - 轉向對應（steer_map）：舵機中位 trim 不在 0.5 時，drive_to_vesc_bridge 左右兩側的行程不一樣，
          右轉實際只有指令的 0.86 倍、最多 0.36 rad（trim 0.55）。順時針的賽道一直右轉，車子一直比預測偏外。
        - 延遲（delay_steps）：Pure Pursuit 算出來的指令要等 overtake_supervisor 下一次 20 Hz 轉發才送出
          （0 ~ 50 ms），再加上 TF 的年齡；用一個控制週期（50 ms）近似。
        - 舵機一階延遲（tau）：跟 overtake_inputs 估計轉角用的 servo_tau 同一個值。
    sim/_track_*：沒有這三項時，速度 1 m/s 以上、曲率變化大的路段，0.8 秒後實際比預測偏外平均 2.3 cm、
    最多 13 cm；加上之後平均 0.4 cm、最多 6.5 cm。
    response：steering.SteerResponse（上面三項）。
    """

    def __init__(self, points, speed, lookahead, wheelbase, max_steer, offset, response=None):
        super().__init__(points, speed, lookahead, wheelbase, max_steer)
        self.offset = offset
        self.response = response          # steering.SteerResponse；None = 指令直接當實際轉角（舊的行為）

    def plan(self, pose, lookahead=None):
        pose = np.array(pose, float)
        pose[0] -= self.offset * math.cos(pose[2])
        pose[1] -= self.offset * math.sin(pose[2])
        action, info = super().plan(pose, lookahead)
        if self.response is not None:
            action = np.array(action, float)
            action[0] = self.response(action[0])
        return action, info


MODE_IDS = {'cruise': TargetPath.CRUISE, 'follow': TargetPath.FOLLOW, 'pass': TargetPath.PASS,
            'return': TargetPath.RETURN}


def lane_select(selector, state, ctx):
    """在背景執行緒跑：用這一筆狀態做一次決策。回傳 (selector 副本, TargetPath, 診斷 dict, 完成時間)。"""
    t_start = monotonic()
    steer, v = state.steering, state.ego
    model, config = ctx['rollout_model'], ctx['config']
    actual = ctx['steer_map']                # 指令 -> 前輪實際角度（見 RearAxlePP）
    angle = actual(steer.measured_angle_rad)

    def make_rollout(wall_clearance):
        return OD.SingleTrackRollout(
            ctx['controller'], ctx['ego_body'], ctx['occupancy'], params=model, timestep=model['timestep'],
            steer_ticks=5, pair_clearance=.05, wall_clearance=wall_clearance,
            physics_tick=steer.phase_ticks,
            state=[v.pose.x, v.pose.y, angle, v.speed_mps / math.cos(state.slip_angle_rad),
                   v.pose.theta, state.yaw_rate_radps, state.slip_angle_rad],
            steer_buffer=[actual(a) for a in steer.delay_buffer_rad])
    rollout = make_rollout(ctx['wall_clearance'])
    lookahead = config.pp_lookahead_m
    o = state.opponent
    rate = max(0.0, o.speed_mps * math.cos(o.e_psi_rad) / o.jacobian)
    wheelbase = model['lf'] + model['lr']
    max_steer = min(model['s_max'], -model['s_min'])
    predicted = {}

    def lead_prediction(steps):
        """前車預測：等速前進、沿它的固定路線走（保持目前離路線的偏差）。

        原版 _predict_lead 是「保持目前的橫向位置」。但前車的路線在寬路段結束時會從內側回到參考線，
        也就是往超車道這一側移 0.25 m：橫向位置固定的話，預測的兩車間距會比實際大那麼多。
        """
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
        # 往前看多久：路徑扣掉車後那一段、前視距離和餘裕之後，用「這次要開的速度」走得完的時間
        # （原版固定 2 m 的路徑、巡航速度：1.3 秒。超車時速度比較快，路徑也跟著加長，看的時間一樣久）
        # relaxed：只用在離牆太近、要低速開回參考線時：離牆餘裕縮到最小（兩車間距不變）
        # speed = 0：停車時附的路徑（照它煞停會不會撞）
        arc = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
        top = max(selector.cruise_speed, v.speed_mps, speed)
        times, lead_centres = lead_prediction(max(1, int(min(2.0, (arc - 0.3 - lookahead - 0.15) / top) / 0.05)))
        response = SteerResponse(actual, ctx['steer_delay_steps'], ctx['servo_tau'], held=steer.held_command_rad,
                                 angle=angle)
        pp = RearAxlePP(xy, config.speed_mps, lookahead, wheelbase, max_steer, ctx['center_offset'], response)
        check = make_rollout(0.0) if relaxed else rollout
        # 注意：兩台都停著、車距已經小於要求的間距時，每一條路徑在第 0 步就會被拒絕，後車不會再動（前車的防撞也
        # 看到後車擋在路線旁而不動）。試過在這時放寬成「車距不再縮小就可以走」：後車開走的過程中車身實際距離
        # 還是從 8 cm 掉到 5 cm（預測用圓盤近似車身，角落算不準），所以沒有採用 —— 寧可兩台停著等人處理
        return check(pp, speed, lead_centres, rate, times, held_steering=actual(steer.held_command_rad))

    now = OD.stamp_ns(state.header.stamp) / 1e9
    ego = dict(s=v.s_m, d=v.d_m, e_psi=v.e_psi_rad, jacobian=v.jacobian, speed=v.speed_mps, time=now)
    lead = dict(s=o.s_m, d=o.d_m, speed=o.speed_mps, gap=state.delta_s_unwrapped_m)
    result = selector(ego, lead, evaluate)

    target = TargetPath(header=state.header, state_id=state.state_id, plan_id=state.state_id,
                        geometry_id=state.geometry_id, reason=result['mode'],
                        valid_until=(Time.from_msg(state.header.stamp)
                                     + Duration(seconds=OD.MAX_PLAN_AGE)).to_msg())
    if result['xy'] is not None and result['speed'] <= 0:
        # 要停車（pass_wait / follow_wait / yield）：mode = STOP，但附上路徑。
        # Pure Pursuit 速度給 0、方向繼續沿這條路徑修正，直到車子停下（方向盤直接回正的話，彎道上會滑向牆）
        target.mode = TargetPath.STOP
        target.points = [Point(x=float(x), y=float(y)) for x, y in result['xy']]
    elif result['xy'] is not None:
        target.mode = MODE_IDS[result['mode']]
        target.target_speed_mps = result['speed']
        target.candidate_id = result['candidate_id']
        target.points = [Point(x=float(x), y=float(y)) for x, y in result['xy']]
    info = dict(result['info'], mode=result['mode'], speed=round(result['speed'], 2),
                ego_s=round(v.s_m, 2), ego_d=round(v.d_m, 3), ego_v=round(v.speed_mps, 2),
                lead_s=round(o.s_m, 2), lead_d=round(o.d_m, 3), lead_v=round(o.speed_mps, 2),
                passes=selector.completed_passes, aborts=selector.aborted_passes,
                last_abort=selector.last_abort)
    info['calc_ms'] = round(1000.0 * (monotonic() - t_start), 1)     # 這一輪算了多久（看車上電腦夠不夠快）
    return selector, target, info, monotonic()


class LaneDecision(TunableDecision):
    """車道版決策：收到最新的相對狀態就直接算（不經過 path_generation），算完馬上發布。"""

    def __init__(self):
        self.lane_selector = None
        super().__init__()
        p = self.declare_parameter
        p('cruise_speed', 0.0)        # m/s；0 = 用地圖資產的 speed_mps
        p('follow_gap', 1.2)          # m，跟車時兩車中心沿賽道的距離（太近會來不及切到超車道）
        p('return_gap', 0.9)          # m，超到前方這麼遠才回參考線
        p('lane_buffer', 0.06)        # m，並排時在最小間距之外多留的橫向距離
        p('wall_clearance', 0.05)     # m，預測時車身圓盤離牆至少多遠（另加 0.02）
        p('retry_s', 3.0)             # 放棄超車後隔多久才再試
        p('ego_accel', 1.5)           # m/s²，預演時假設這台車的加速度
        p('pass_speed', 0.0)          # m/s，超車時最高可以開多快（0 = 跟巡航一樣）。實際用多快由策略依前車車速決定
        p('lat_accel', 1.5)           # m/s²，超車道上彎道的限速：v² × 曲率 不超過這個值（越大越快，但追蹤誤差也越大）
        p('ego_center_offset', 0.17)  # m，後輪軸（base_link）到車身中心；跟 overtake_inputs 的同名參數一樣
        p('lead_bay', 0.25)           # m，前車的固定路線在寬的路段往內側靠多少：要跟匯出給前車的路線一樣
        #                               （0 = 前車走純參考線；這張地圖那樣沒有地方可以超）
        # ---- 預測用的實車轉向 / 加減速（見 RearAxlePP、steering.SteerMap；實車要量）----
        # 舊的行為：steer_model:=ideal servo_tau:=0.0 steer_delay_steps:=0 ego_brake:=0.0 stop_check:=false
        p('steer_model', 'servo')     # servo：照 drive_to_vesc_bridge + 舵機中位 trim 算左右實際轉角；ideal：指令 = 實際
        p('servo_span', 0.35)         # 舵機值離中位這麼多 = 前輪轉 servo_steer_max（線性）
        p('servo_steer_max', 0.42)    # rad，舵機 / 機構的最大轉角
        p('servo_left_end', 0.15)     # 跟 drive_to_vesc_bridge 的 servo_left / servo_right / max_steering 一樣
        p('servo_right_end', 0.85)
        p('bridge_max_steering', 0.42)
        p('servo_center', 0.0)        # 0 = 讀 calibration/servo_trim.yaml（跟 drive_to_vesc_bridge 一樣）
        p('servo_tau', 0.06)          # s，舵機一階延遲（跟 overtake_inputs 的 servo_tau 一樣）
        p('steer_delay_steps', 1)     # Pure Pursuit 指令多晚到舵機（overtake_supervisor 20 Hz 轉發 + TF 年齡），單位 50 ms
        p('ego_brake', 3.5)           # m/s²，預測用的煞車 / 加速度上限（0 = 核心參數 9.51：煞車距離算太短，1.4 m/s 時差 17 cm）
        p('stop_check', True)         # 要停車時附的路徑：挑「照它煞停」最安全的（strategy.LaneSelector.stop_path）
        p('feasible_lane', False)     # 試驗用，預設關：超車道修成轉得過去的形狀（strategy.LaneMap.feasible）。
        #                               模擬：窄圖的長時間停車變 0，但超車次數少很多、預設地圖變差（sim/_track_*）
        self.job_started = 0.0
        self.last_result_t = -1.0
        # 後車自己的定位跳動後，先停這麼久再恢復（定位剛跳完的那一兩秒，位置可能差幾十公分，照著開會開去撞牆）
        self.ego_jump_hold = float(self.declare_parameter('ego_jump_hold_s', 2.0).value)
        self.ego_jump_m = float(self.declare_parameter('ego_jump_m', 0.12).value)     # m，見 receive_state
        self.ego_last = None
        self.hold_until = -1.0
        self.allow_pass, self.inhibit_reason = True, ''
        self.info_pub = self.create_publisher(String, '/overtake/decision', 10)
        self.create_subscription(String, '/overtake/opponent_check', self.on_check, 10)
        self.create_timer(0.01, self.poll)
        if self.geometry is not None:
            self.build_lanes()

    def on_check(self, msg):
        """opponent_check 節點（雷達交叉驗證 / 定位健康度）：有問題時不開始新的超車。"""
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.allow_pass = bool(d.get('allow_pass', True))
        self.inhibit_reason = str(d.get('reason', ''))

    def receive_map(self, msg):
        self.lane_selector = None
        super().receive_map(msg)
        if self.geometry is not None and hasattr(self, 'info_pub'):
            self.map_msg = msg
            self.build_lanes()
        elif self.geometry is not None:
            self.map_msg = msg

    def build_lanes(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        msg, config = self.map_msg, self.controller.config
        bundle = Path(g('maps_root')) / msg.map_id / msg.bundle_id
        try:
            domain = MillimetreDomain.load(bundle / 'domain', self.geometry,
                                           expected_margin=config.safety_margin_m)
        except (OSError, ValueError, KeyError) as exc:
            self.get_logger().error(f'安全域載入失敗，無法建立超車車道：{exc}')
            self.geometry = None
            return
        fast = fast_sampling.fast_curve(self.geometry)
        steer_map = self.steer_map()
        wheelbase = self.model['lf'] + self.model['lr']
        max_steer = min(self.model['s_max'], -self.model['s_min'])
        # 可用空間 / 前車路線用對稱的上限（跟匯出前車路線的 refline.py 一致）；左右實際轉得過去的曲率另外給
        # （steer_kappa：超車道修形、換道長度用）。內縮量固定：refline.py 用的是同一個常數，兩邊要一樣
        lanes = LaneMap(fast.sample, self.geometry.curve.L, domain.arrays['lower'], domain.arrays['upper'],
                        domain.step, inset=LANE_INSET, kappa_max=0.9 * math.tan(max_steer) / wheelbase,
                        steer_kappa=steer_map.kappa_max(wheelbase, 0.9))
        ego, lead = self.body, self.selector.body
        cruise = float(g('cruise_speed')) or config.speed_mps
        if not 0.2 <= cruise <= config.speed_mps:
            raise ValueError(f'cruise_speed 必須在 0.2 ~ {config.speed_mps} m/s（地圖資產的速度上限）')
        options = dict(
            ego_length=ego.length, ego_width=ego.width,
            lead_length=lead.length, lead_width=lead.width, pair_clearance=self.pair_clearance,
            follow_gap=float(g('follow_gap')), return_gap=float(g('return_gap')),
            lane_buffer=float(g('lane_buffer')), retry_s=float(g('retry_s')),
            path_length=config.lookahead_m, ego_accel=float(g('ego_accel')), lead_bay=float(g('lead_bay')),
            feasible_lane=bool(g('feasible_lane')), stop_check=bool(g('stop_check')))
        self.lane_selector = sel = LaneSelector(lanes, cruise, pass_speed=float(g('pass_speed')),
                                                lat_accel=float(g('lat_accel')), **options)
        brake = float(g('ego_brake'))
        if brake and not 0.5 <= brake <= 15.0:
            raise ValueError('ego_brake 必須在 0.5 ~ 15 m/s²（0 = 用核心參數）')
        # 核心的 pid()：加速 kp = 10 a_max / v_max、煞車 kp = 10 a_max / -v_min，上限 a_max。
        # 換成實車的量級：上限 ego_brake，加減速都是 kp 8（時間常數約 0.13 s）
        rollout_model = self.model if not brake else dict(
            self.model, a_max=brake, v_max=10.0 * brake / 8.0, v_min=-10.0 * brake / 8.0)
        delay_steps, tau = int(g('steer_delay_steps')), float(g('servo_tau'))
        if not (0 <= delay_steps <= 3 and 0.0 <= tau <= 0.3):
            raise ValueError('steer_delay_steps 必須在 0 ~ 3、servo_tau 在 0 ~ 0.3 s')
        self.ctx = dict(model=self.model, rollout_model=rollout_model, config=config, controller=self.controller,
                        ego_body=ego, lead_body=lead, occupancy=self.occupancy, sample=fast.sample,
                        wall_clearance=float(g('wall_clearance')),
                        center_offset=float(g('ego_center_offset')), steer_map=steer_map,
                        steer_delay_steps=delay_steps, servo_tau=tau)
        self.get_logger().info(
            f'預測用的轉向：左轉最多 {math.degrees(steer_map.max_left):.1f}°（實際 = 指令 × {steer_map.gain_left:.2f}），'
            f'右轉最多 {math.degrees(steer_map.max_right):.1f}°（× {steer_map.gain_right:.2f}）；'
            f'指令延遲 {50 * delay_steps} ms + 舵機 {tau * 1000:.0f} ms，煞車 {brake or self.model["a_max"]:.1f} m/s²'
            + ('' if g('steer_model') == 'ideal' else '（steer_model:=servo，舵機中位 / 行程是估計值，實車要量）'))
        zones = [f'{name}側 s = {a:.1f} ~ {b:.1f} m（長 {(b - a) % lanes.L + lanes.ds:.1f} m）'
                 for side, name in ((1, '左'), (-1, '右')) for a, b in sel.zones[side]]
        self.get_logger().info(
            f'車道版策略：賽道一圈 {lanes.L:.1f} m，巡航 {cruise:.2f} m/s，超車最高 {sel.pass_max:.2f} m/s，'
            f'並排時兩車中心至少相距 {sel.sep:.2f} m；'
            f'可以並排的路段：{"；".join(zones) if zones else "沒有（賽道太窄，只會跟車）"}')
        self.get_logger().info(f'前車的固定路線（後車以為前車走這條）：{describe(lanes.s, sel.line)}')
        if not zones:
            self.get_logger().warn('⚠ 這張地圖沒有可以並排的路段（賽道不夠寬）：只會跟車，不會超車。'
                                   '地圖是當天搭的：要超車就把某一段直線加寬（兩台車並排大約要 1.1 m 寬、2 m 長）；'
                                   '筆電上可以先用 sim/mapcheck.py 檢查')
            return
        # 這張地圖上，前車各種車速時後車超車至少要多快（離線分析：前車等速走它的路線、後車從跟車開始）
        probe = LaneSelector(lanes, cruise, pass_speed=max(2.4, sel.pass_max), lat_accel=float(g('lat_accel')),
                             **options)
        sel.speed_table = [(round(float(v), 2), probe.min_pass_speed(float(v))[0]) for v in np.arange(0.2, 0.85, 0.1)]
        for v, need in sel.speed_table:
            if need is None:
                text = '超不過（這張地圖的寬路段不夠長）：只會跟車'
            elif need > sel.pass_max + 1e-6:
                text = f'後車超車要 {need:.1f} m/s 以上，現在的上限 {sel.pass_max:.1f}：只會跟車（把速度上限調高才超得過）'
            else:
                text = f'後車超車用 {need:.1f} m/s 以上：可以超'
            self.get_logger().info(f'  前車 {v:.1f} m/s → {text}')
        # 一行結論：前車車速要設多少（前車的 cruise_speed 在前車那台設定，這裡只能提醒）
        advice = speed_advice(sel.speed_table, sel.pass_max)
        say = self.get_logger().warn if advice['lead_max'] is None else self.get_logger().info
        for line in advice['lines']:
            say(line)

    def steer_map(self):
        """轉向指令 -> 實際轉角（見 steering.SteerMap）。舵機中位跟 drive_to_vesc_bridge 一樣讀 servo_trim.yaml。"""
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        model = str(g('steer_model'))
        if model not in ('servo', 'ideal'):
            raise ValueError('steer_model 必須是 servo 或 ideal')
        center = float(g('servo_center'))
        if not center:
            center = 0.5
            try:
                from car_calibration import servo_trim
                center = servo_trim.load_center(center)
            except ImportError:
                pass
        return SteerMap(center, float(g('servo_left_end')), float(g('servo_right_end')),
                        float(g('bridge_max_steering')), float(g('servo_span')), float(g('servo_steer_max')),
                        ideal=model == 'ideal')

    def receive_state(self, msg):
        # 核心只在「跳動的那一筆」標示 localization_jump，下一筆就照新位置繼續算；
        # tick() 每 100 ms 才看一次最新的一筆，剛好沒看到就漏掉了，所以每一筆都檢查
        jumped = 'ego=localization_jump' in (msg.reason or '')
        # 核心的跳動門檻是「最高車速 3 m/s × 間隔 + 0.15 m」，0.2~0.4 m 的跳動會漏掉：車子就照錯的位置繼續開。
        # 這裡再比一次：兩筆位置的距離，比「照量到的車速（馬達轉速，跟定位無關）能走的」多出 ego_jump_m 就算跳動
        if msg.reason:
            self.ego_last = None
        else:
            t, e = OD.stamp_ns(msg.header.stamp) * 1e-9, msg.ego
            if self.ego_last is not None and 0.0 < t - self.ego_last[0] < 0.5:
                t0, x0, y0, v0 = self.ego_last
                reach = 1.5 * max(v0, e.speed_mps, 0.3) * (t - t0) + self.ego_jump_m
                jumped = jumped or math.hypot(e.pose.x - x0, e.pose.y - y0) > reach
            self.ego_last = (t, e.pose.x, e.pose.y, e.speed_mps)
        if jumped:
            self.hold_until = monotonic() + self.ego_jump_hold
            self.target_pub.publish(self.stop_target(self.get_clock().now(), msg.reason or 'ego_localization_jump'))
        super().receive_state(msg)

    def stop_target(self, now, reason):
        target = TargetPath(mode=TargetPath.STOP, reason=reason)
        target.header.frame_id = 'map'
        target.header.stamp = now.to_msg()
        target.valid_until = (now + Duration(seconds=OD.PERIOD)).to_msg()
        if self.latest:
            target.state_id = self.latest.state_id
            target.geometry_id = self.latest.geometry_id
        return target

    def poll(self):
        """決策算完就發布（每 10 ms 看一次）。"""
        if self.job is None or not self.job.done():
            return
        job, self.job = self.job, None
        now = self.get_clock().now()
        try:
            selector, target, info, _ = job.result()
        except Exception as exc:         # 背景計算出任何錯：這一輪不發路徑（tick 會發 STOP），節點不能因此死掉
            self.get_logger().error(f'決策計算失敗：{type(exc).__name__}: {exc}', throttle_duration_sec=1.)
            return
        took = monotonic() - self.job_started
        if took > OD.PERIOD:             # 正常 < 50 ms；超過 2 個週期這一輪就作廢（下面），車子會頓一下
            self.get_logger().warn(f'決策這一輪算了 {1000 * took:.0f} ms（超過 {2000 * OD.PERIOD:.0f} ms 就作廢）：'
                                   '車上電腦太忙或在省電模式', throttle_duration_sec=2.)
        reason = OD.state_issue(self.latest, self.geometry, now.nanoseconds)
        if (reason or not OD.feedback_ok(self.latest, self.model, self.frame)
                or now.nanoseconds >= OD.stamp_ns(target.valid_until)
                or monotonic() - self.job_started > 2 * OD.PERIOD or monotonic() < self.hold_until):
            return                       # 算太久或輸入已經失效：丟掉，tick() 會發 STOP
        self.lane_selector = selector
        self.last_result_t = monotonic()
        self.target_pub.publish(target)
        info['inhibit'] = '' if self.allow_pass else self.inhibit_reason
        self.info_pub.publish(String(data=json.dumps(info, ensure_ascii=False)))

    def tick(self):
        now = self.get_clock().now()
        reason = OD.state_issue(self.latest, self.geometry, now.nanoseconds)
        if reason and 'ego=localization_jump' in reason:
            self.hold_until = monotonic() + self.ego_jump_hold
        elif not reason and monotonic() < self.hold_until:
            reason = 'ego_localization_settling'       # 定位剛跳動過：停著等它穩定
        if not reason and self.lane_selector is None:
            reason = 'waiting_for_map'
        feedback = not reason and OD.feedback_ok(self.latest, self.model, self.frame)
        if reason or not feedback:
            # 輸入有問題：立刻停車（Pure Pursuit 收到就把手上的路徑丟掉）
            why = reason or 'missing_or_invalid_rollout_feedback'
            self.target_pub.publish(self.stop_target(now, why))
            if self.lane_selector is not None and self.lane_selector.side is not None \
                    and monotonic() - self.last_result_t > 1.0:
                self.lane_selector.reset()       # 資料斷太久：超車狀態作廢，恢復後重新判斷
            return
        if monotonic() - self.last_result_t > 1.5 * OD.PERIOD:
            self.target_pub.publish(self.stop_target(now, 'no_timely_plan'))
        if self.job is not None:
            return
        state = self.latest
        stamp = OD.stamp_ns(state.header.stamp)
        if stamp <= self.last_used:
            return
        self.last_used = stamp
        self.lane_selector.allow_pass = self.allow_pass
        self.job_started = monotonic()
        self.job = self.pool.submit(lane_select, copy(self.lane_selector), state, self.ctx)


def run(node_class):
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    run(LaneDecision)


def main_stock():
    run(TunableDecision)
