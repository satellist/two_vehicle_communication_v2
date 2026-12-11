"""python3 -m pytest -q test/test_strategy.py   （不需要 ROS）

用一條合成的賽道（兩段直線 + 兩個半圓）測車道版策略：前車不讓路、等速繞圈，後車自己超。
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from car_overtake.strategy import (LaneMap, LaneSelector, blend_length, pair_geometry, reachable,  # noqa: E402
                                   speed_advice, wrap_gap)

STRAIGHT, RADIUS = 6.0, 1.5
LENGTH = 2 * STRAIGHT + 2 * math.pi * RADIUS


def sample(q):
    """順時針的操場形賽道（曲率 <= 0）。"""
    q = np.mod(np.atleast_1d(np.asarray(q, float)), LENGTH)
    xy, tan, kappa = np.zeros((len(q), 2)), np.zeros((len(q), 2)), np.zeros(len(q))
    arc = math.pi * RADIUS
    for i, s in enumerate(q):
        if s < STRAIGHT:
            xy[i], tan[i] = (s, 0.0), (1.0, 0.0)
        elif s < STRAIGHT + arc:
            a = (s - STRAIGHT) / RADIUS
            xy[i] = (STRAIGHT + RADIUS * math.sin(a), -RADIUS + RADIUS * math.cos(a))
            tan[i], kappa[i] = (math.cos(a), -math.sin(a)), -1.0 / RADIUS
        elif s < 2 * STRAIGHT + arc:
            u = s - STRAIGHT - arc
            xy[i], tan[i] = (STRAIGHT - u, -2 * RADIUS), (-1.0, 0.0)
        else:
            a = (s - 2 * STRAIGHT - arc) / RADIUS
            xy[i] = (-RADIUS * math.sin(a), -RADIUS - RADIUS * math.cos(a))
            tan[i], kappa[i] = (-math.cos(a), math.sin(a)), -1.0 / RADIUS
    return xy, tan, np.arctan2(tan[:, 1], tan[:, 0]), kappa


def lanes(half_width):
    """half_width(s) -> 車身中心可以離參考線多遠（左右一樣）。"""
    step = 0.01
    s = np.arange(int(LENGTH / step)) * step
    w = np.array([half_width(x) for x in s])
    return LaneMap(sample, LENGTH, -w, w, step, inset=0.0)


def wide_on_first_straight(s):
    return 0.75 if 0.5 < s < 5.5 else 0.2


TABLE_S = np.arange(int(LENGTH / 0.02)) * 0.02
TABLE_XY, TABLE_TAN = sample(TABLE_S)[:2]


def frenet(xy):
    """xy[n,2] -> (s, d)：找最近的參考線取樣點。"""
    index = np.argmin(((xy[:, None, :] - TABLE_XY[None, :, :]) ** 2).sum(axis=2), axis=1)
    off = xy - TABLE_XY[index]
    return TABLE_S[index], off[:, 0] * -TABLE_TAN[index, 1] + off[:, 1] * TABLE_TAN[index, 0]


def rollout(selector, lead_s, lead_speed, lead_d):
    """代替實車的 SingleTrackRollout：沿路徑等速往前走，前車照它的路線等速走，太近就拒絕。"""
    def evaluate(xy, speed, relaxed=False):
        s, d = frenet(np.asarray(xy))
        arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
        horizon = min(2.0, (arc[-1] - 0.95) / max(1.0, speed))       # 跟實車的 rollout 一樣看 1.3 秒左右
        for t in np.arange(0.0, horizon + 0.01, 0.1):
            i = min(len(s) - 1, int(np.searchsorted(arc, 0.25 + speed * t)))
            q = lead_s + lead_speed * t
            side = d[i] - (selector.line_at(q) if lead_d is None else lead_d)
            along = max(0.0, abs(wrap_gap(q - s[i], LENGTH)) - selector.span)
            if side * side + along * along < selector.sep ** 2:      # 跟實車一樣：圓盤中心的距離
                return dict(safe=False, reason='predicted_pair_clearance')
        return dict(safe=True, reason='')
    return evaluate


def drive(selector, lead_speed, seconds, gap=1.2, lead_d=None, lead_s=8.0, glitch=None):
    """很簡化的閉迴路：後車朝選到的速度加減速、沿賽道前進，橫向位置直接等於路徑的第 13 個點（約 0.3 m 前）。"""
    L = selector.lanes.L
    ego_s, ego_d, ego_v, modes, infos = lead_s - gap, 0.0, lead_speed, [], []
    lap_gap = gap
    for k in range(int(seconds / 0.1)):
        now = 0.1 * k
        d_lead = selector.line_at(lead_s) if lead_d is None else lead_d
        lead = dict(s=lead_s % L, d=d_lead, speed=lead_speed, gap=lap_gap)
        if glitch:
            lead = glitch(now, lead)
        out = selector(dict(time=now, s=ego_s % L, d=ego_d, e_psi=0.0, speed=ego_v), lead,
                       rollout(selector, lead_s, lead_speed, lead_d))
        modes.append(out['mode'])
        infos.append(out['info'])
        ego_v += float(np.clip(out['speed'] - ego_v, -0.35, 0.15))     # 加速 1.5、減速 3.5 m/s²
        if out['xy'] is not None:
            xy = out['xy'][13]
            ref, tan = sample([ego_s + 0.05])[:2]
            ego_d = float((xy - ref[0]) @ np.array([-tan[0, 1], tan[0, 0]]))
        ego_s += ego_v * 0.1
        lead_s += lead_speed * 0.1
        lap_gap = lead_s - ego_s
        assert abs(lap_gap) > 0.51 or abs(ego_d - d_lead) > 0.27, (now, lap_gap, ego_d, d_lead)  # 車身沒有重疊
    return modes, infos, lap_gap


def test_wrap_gap_and_blend():
    assert wrap_gap(-8.0, 9.0) == 1.0
    assert wrap_gap(4.4, 9.0) == 4.4
    assert blend_length(0.5) == math.sqrt(6 * 0.5 / 1.2)
    assert blend_length(0.01) == 0.8


def test_reachable_is_a_lower_envelope_with_limited_growth():
    room = np.full(400, 0.8)
    room[100:110] = 0.1
    out = reachable(room, 0.02)
    assert (out <= room + 1e-12).all()
    assert out[105] == 0.1
    r = 0.6                                           # 離窄處 0.6 m：最多寬 0.1 + 0.6² / 4
    assert abs(out[110 + int(r / 0.02)] - (0.1 + r * r / 4)) < 0.03


def test_pair_geometry_matches_three_disc_body():
    sep, span, need = pair_geometry(0.51, 0.27, 0.51, 0.27, 0.15)
    assert abs(sep - (2 * math.hypot(0.085, 0.135) + 0.15 + 0.04)) < 1e-9
    assert abs(span - 0.34) < 1e-9 and abs(need - sep - 0.06) < 1e-9


def test_lead_line_moves_aside_only_where_wide_and_pass_zone_found():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    assert abs(sel.line_at(3.0)) > 0.2 and abs(sel.line_at(10.0)) < 1e-6
    side = 1 if sel.line_at(3.0) < 0 else -1          # 前車靠一邊，超車道在另一邊
    assert sel.zones[side] and not sel.zones[-side]
    lane = sel.pass_lane(side, 0.0)
    assert lane[int(3.0 / sel.lanes.ds)] > 0.25
    assert lane[int(10.0 / sel.lanes.ds)] == 0.0      # 其餘路段超車道就是參考線
    assert (lane <= sel.lanes.room[side] + 1e-9).all()


def test_passes_a_steady_lead_without_any_yielding():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    modes, _, gap = drive(sel, 0.3, 40.0, lead_s=LENGTH - 6.0)
    assert sel.completed_passes >= 1
    assert 'pass' in modes and modes[-1] == 'cruise' and gap < -1.0
    assert not {'yield', 'pass_wait'} & set(modes)


def test_follows_when_lead_is_too_fast_or_track_is_narrow():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    modes, infos, gap = drive(sel, 0.8, 40.0, lead_s=LENGTH - 6.0)
    assert sel.completed_passes == 0 and 'pass' not in modes and gap > 0.8
    narrow = LaneSelector(lanes(lambda s: 0.2), 1.0, lead_bay=0.25)
    assert not narrow.zones[1] and not narrow.zones[-1]
    modes, infos, gap = drive(narrow, 0.3, 30.0)
    assert 'pass' not in modes and gap > 0.8
    assert infos[-1]['preview']['reason'] == 'no_zone'


def test_follow_keeps_follow_gap_and_handles_wrapped_lap_difference():
    sel = LaneSelector(lanes(lambda s: 0.2), 1.0, follow_gap=1.2)
    modes, _, gap = drive(sel, 0.3, 20.0, gap=1.2 - 3 * LENGTH)      # 圈數差不是 0：不能把車停住
    assert abs(wrap_gap(gap, LENGTH) - 1.2) < 0.2 and modes[-1] == 'follow'


def test_finished_lane_change_does_not_come_back_half_a_lap_later():
    """換道走完之後要丟掉換道起點，否則半圈之後環狀距離折回負值，路徑又跳回換道起點的橫向位置。"""
    sel = LaneSelector(lanes(lambda s: 0.6), 1.0)
    xy, anchor = sel.route('ref', 1.0, 0.3)
    assert anchor[3] is not None
    sel.anchor = anchor
    worst = 0.0
    for s in np.arange(1.0, 1.0 + LENGTH, 0.1):
        xy, sel.anchor = sel.route('ref', s % LENGTH, 0.0)
        if s > 4.0:
            ref = sample(np.linspace(s - 0.25, s + 2.0, len(xy)))[0]
            worst = max(worst, float(np.abs(xy - ref).max()))
    assert sel.anchor[3] is None and worst < 1e-6


def test_distrusts_lead_data_that_jumps_freezes_or_leaves_its_line():
    for glitch, reason in (
            (lambda t, lead: dict(lead, s=(lead['s'] + (0.8 if t > 3.0 else 0.0)) % LENGTH), 'lead_pose_jump'),
            (lambda t, lead: dict(lead, s=5.0) if t > 3.0 else lead, 'lead_pose_jump'),
            (lambda t, lead: dict(lead, d=lead['d'] + 0.2), 'lead_off_line'),
            (lambda t, lead: dict(lead, speed=0.3 + (0.2 if int(t) % 2 else 0.0)), 'lead_speed_unsteady')):
        sel = LaneSelector(lanes(lambda s: 0.2), 1.0)
        _, infos, _ = drive(sel, 0.3, 6.0, glitch=glitch, lead_s=3.0)
        assert reason in {i['distrust'] for i in infos}, reason
    sel = LaneSelector(lanes(lambda s: 0.2), 1.0)
    _, infos, _ = drive(sel, 0.3, 6.0, lead_s=3.0)
    assert {i['distrust'] for i in infos} == {''}


def test_no_new_pass_while_inhibited_or_distrusted():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    sel.allow_pass = False
    modes, infos, _ = drive(sel, 0.3, 40.0, lead_s=LENGTH - 6.0)
    assert 'pass' not in modes and sel.completed_passes == 0
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    modes, infos, _ = drive(sel, 0.3, 40.0, lead_s=LENGTH - 6.0, glitch=lambda t, lead: dict(lead, d=lead['d'] + 0.2))
    assert 'pass' not in modes


def test_recovers_at_low_speed_when_normal_wall_margin_rejects_everything():
    sel = LaneSelector(lanes(lambda s: 0.2), 1.0)

    def near_wall(xy, speed, relaxed=False):
        return dict(safe=relaxed, reason='predicted_wall_clearance')
    out = sel(dict(time=0.0, s=1.0, d=0.15, e_psi=0.0, speed=0.4), dict(s=5.0, d=0.0, speed=0.3, gap=4.0), near_wall)
    assert out['xy'] is not None and out['speed'] == 0.3 and out['info']['note'] == 'recover'

    def hopeless(xy, speed, relaxed=False):
        return dict(safe=False, reason='predicted_wall_clearance')
    out = sel(dict(time=0.1, s=1.0, d=0.15, e_psi=0.0, speed=0.4), dict(s=5.0, d=0.0, speed=0.3, gap=4.0), hopeless)
    assert out['speed'] == 0.0 and out['mode'] == 'yield'        # 停車（xy 是煞車時繼續沿著走的路徑）


# ---------------- 超車速度規劃：不同的前車 / 後車速度組合 ----------------
def fast_selector(top=2.0, **kw):
    return LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25, pass_speed=top, **kw)


def test_speed_ladder_and_lane_speed_limit():
    sel = fast_selector(1.7)
    assert [round(v, 2) for v in sel.ladder] == [1.0, 1.2, 1.4, 1.6, 1.7]
    side = 1 if sel.zones[1] else -1
    cap, gate = sel.cap[side], sel.gate[side]
    assert cap.max() <= 1.7 + 1e-9 and cap.min() >= 1.0 - 1e-9
    assert np.allclose(cap[gate == 0.0], 1.0)                     # 超車道 = 參考線的地方用巡航速度
    assert cap[int(3.0 / sel.lanes.ds)] > 1.5                     # 直線上比巡航快很多
    ahead = np.roll(cap, -1)                                      # 前面要慢下來的地方，來得及用 brake 減速
    assert (cap ** 2 <= ahead ** 2 + 2 * sel.brake * sel.lanes.ds + 1e-9).all()
    same = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    assert same.ladder == [1.0] and np.allclose(same.cap[side], 1.0)      # 沒有給超車速度：跟以前一樣


def test_needed_pass_speed_grows_with_lead_speed():
    sel = fast_selector(2.4)
    need = [sel.min_pass_speed(v)[0] for v in (0.3, 0.5, 0.7)]
    assert need[0] == 1.0 and None not in need
    assert need[0] <= need[1] <= need[2] and need[2] > need[0]
    assert fast_selector(1.2).min_pass_speed(1.0)[0] is None      # 上限不夠快：超不過


def test_picks_a_faster_pass_for_a_faster_lead_and_follows_when_too_fast():
    tops = {}
    for v_lead in (0.3, 0.6):
        sel = fast_selector(2.0)
        modes, infos, gap = drive(sel, v_lead, 60.0, lead_s=LENGTH - 6.0)
        assert sel.completed_passes >= 1 and gap < -1.0, v_lead
        assert not {'yield', 'pass_wait'} & set(modes)
        tops[v_lead] = max(i['preview']['top'] for i in infos if i['preview'] and 'top' in i['preview'])
    assert tops[0.6] > tops[0.3]
    sel = fast_selector(1.2)                                      # 前車 0.9：後車最多 1.2 追不過，只能跟車
    modes, infos, gap = drive(sel, 0.9, 40.0, lead_s=LENGTH - 6.0)
    assert sel.completed_passes == 0 and 'pass' not in modes and gap > 0.8


def test_does_not_start_long_before_the_wide_section():
    sel = fast_selector(2.0)
    side = 1 if sel.zones[1] else -1
    start = sel.zones[side][0][0]
    # 前車還在寬路段前 6 m：現在開始的話要在窄的地方跟很久，預演不可以說可行
    ok, why = sel.try_speed(2.0, side, 0.0, 1.2, start - 6.0 - 1.2, 0.0, 0.5, 0.0, 0.5)
    assert not ok and why['reason'] in ('blocked', 'timeout', 'lane_closes')
    # 前車快到寬路段了：可行
    assert any(sel.try_speed(2.0, side, 0.0, 1.2, start - back - 1.2, 0.0, 0.5, 0.0, 0.5)[0]
               for back in np.arange(0.0, 2.0, 0.1))


# ---------------- 安全性審查找到的問題 ----------------
def test_lane_change_does_not_jump_back_on_a_long_path():
    """換道走完之後，路徑上離換道起點超過半圈的點不可以又跳回換道前的橫向位置。"""
    track = lanes(lambda s: 0.6)
    start, delta = 8.6, -0.175
    shift = (start, delta, blend_length(delta))
    s = start + np.arange(-0.3, LENGTH - 1.2, 0.05)
    d = track.lateral(s, 1, 0.3, shift)
    lane = track.lane(1, 0.3, s)
    assert np.allclose(d[s < start], lane[s < start] + delta)        # 起點後面：還沒開始換
    assert np.allclose(d[s > start + shift[2]], lane[s > start + shift[2]])
    assert np.all(np.abs(np.diff(d)) < 0.02)                         # 整條路徑沒有跳動


def test_preview_uses_lead_progress_not_body_speed_inside_a_curve():
    """前車走在彎道內側時，沿參考線的進度比車速快：預演要用進度。"""
    track = lanes(lambda s: 0.9)
    common = dict(sep=0.5, span=0.34, return_gap=50.0, v_e=0.5, horizon_s=3.0)
    # 自車和前車都在第一個彎道裡（曲率 -1/1.5，往右彎），前車在自車前面 1.2 m
    s_e = STRAIGHT + 0.5
    inside = track.preview(1, 0.5, 1.2, s_e, 0.5, -0.3, 0.5, 0.5, **common)[1]
    middle = track.preview(1, 0.5, 1.2, s_e, 0.5, 0.0, 0.5, 0.5, **common)[1]
    assert inside['reason'] == middle['reason'] == 'timeout'
    assert abs(middle['lead_travel'] - 0.5 * 3.0) < 0.06
    assert abs(inside['lead_travel'] - 0.5 * 3.0 / (1.0 - 0.3 / RADIUS)) < 0.08    # 快 25%


def test_stopping_keeps_a_path_to_steer_along():
    """要停車時 speed = 0，但還是給路徑：煞車途中 Pure Pursuit 繼續沿著它修正方向。"""
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    never = lambda xy, speed, relaxed=False: dict(safe=False, reason='predicted_wall_clearance')   # noqa: E731
    out = sel(dict(time=0.0, s=1.0, d=0.0, e_psi=0.0, speed=0.8), dict(s=4.0, d=0.0, speed=0.3, gap=3.0), never)
    assert out['mode'] == 'yield' and out['speed'] == 0.0
    assert out['xy'] is not None and len(out['xy']) >= 2


def test_fast_abort_slows_down_in_the_passing_lane_first():
    """超車放棄時車速還比前車快很多、回參考線又走不通：先留在超車道上減速，不要直接切回去或停車。"""
    sel = fast_selector(2.0)
    side = 1 if sel.zones[1] else -1
    start = sel.zones[side][0][0]
    sel.side, sel.offset, sel.pass_top, sel.mode = side, 0.0, 2.0, 'pass'
    sel.distrust_until, sel.distrust_reason = 99.0, 'lead_off_line'      # 資料不可信：要放棄
    ego = dict(time=1.0, s=start + 0.5, d=0.3 * side, e_psi=0.0, speed=1.8)
    lead = dict(s=start + 2.4, d=sel.line_at(start + 2.4), speed=0.4, gap=1.9)

    def evaluate(xy, speed, relaxed=False):      # 回參考線都不安全（還太快）；超車道上慢慢走是安全的
        d_near = frenet(np.asarray(xy))[1][40]       # 路徑上 0.6 m 前的橫向位置：還在超車道上，還是切回去了
        return dict(safe=abs(d_near) > 0.2 and speed < 0.5, reason='predicted_pair_clearance')
    out = sel(ego, lead, evaluate)
    assert out['mode'] == 'pass' and out['speed'] < 0.5 and sel.side == side
    assert out['info']['note'].startswith('slowing_to_abort')
    # 車速降下來、回參考線走得通之後才真的放棄
    out = sel(dict(ego, time=1.1, speed=0.45), lead, lambda xy, speed, relaxed=False: dict(safe=True, reason=''))
    assert sel.side is None and sel.aborted_passes == 1 and out['mode'] in ('follow', 'cruise')


# ---------------- 換地圖（每天的地圖都不一樣）：不能只對某一張地圖有效 ----------------
def test_uniformly_wide_track_is_one_full_lap_zone_and_passes():
    """整圈都夠寬的場地：以前被當成「沒有可並排的路段」，寬的場地永遠不超車。"""
    sel = LaneSelector(lanes(lambda s: 0.9), 1.0, lead_bay=0.25)
    side = 1 if sel.zones[1] else -1
    assert sel.zones[side] and sel.gate[side].min() == 1.0
    modes, _, gap = drive(sel, 0.3, 40.0, lead_s=LENGTH - 6.0)
    assert sel.completed_passes >= 1 and not {'yield', 'pass_wait'} & set(modes)


def bump(s):
    """大部分很窄，只有一段稍微寬一點：前車靠邊之後還是不夠後車並排（以前前車在這裡會靠邊 0.25 m）。"""
    return 0.4 if 2.0 < s < 4.8 else 0.2


def test_lead_stays_on_reference_line_where_nobody_can_pass():
    """沒有任何可並排的路段時，前車不靠邊（靠了只是離牆更近）。"""
    track = lanes(bump)
    need = LaneSelector(track, 1.0).need
    assert not track.pass_runs(1, np.zeros(track.n), need) and not track.pass_runs(-1, np.zeros(track.n), need)
    sel = LaneSelector(track, 1.0, lead_bay=0.25)
    assert not sel.zones[1] and not sel.zones[-1]
    assert np.abs(sel.line).max() == 0.0
    # 可以並排的地圖：前車只在可並排路段附近靠邊，其他地方走參考線
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    side = 1 if sel.zones[1] else -1
    assert np.abs(sel.line).max() > 0.2 and np.all(sel.line[sel.gate[side] == 0.0] == 0.0)


def test_mirrored_track_uses_the_other_side():
    """左右鏡像的地圖（行駛方向反過來）：可並排路段、前車靠邊的方向都跟著對調。"""
    def mirror(q):
        xy, tan, heading, kappa = sample(q)
        return xy * [1, -1], tan * [1, -1], -heading, -kappa
    step = 0.01
    s = np.arange(int(LENGTH / step)) * step
    w = np.array([0.75 if 0.5 < x < 5.5 else 0.2 for x in s])
    inner = np.full(len(s), 0.2)
    a = LaneSelector(LaneMap(sample, LENGTH, -inner, w, step, inset=0.0), 1.0, lead_bay=0.25)
    b = LaneSelector(LaneMap(mirror, LENGTH, -w, inner, step, inset=0.0), 1.0, lead_bay=0.25)
    assert a.zones[1] and not a.zones[-1] and b.zones[-1] and not b.zones[1]
    assert np.allclose(a.line, -b.line)
    assert a.min_pass_speed(0.3) == b.min_pass_speed(0.3)


def test_speed_advice():
    adv = speed_advice([(0.2, 1.0), (0.3, 1.2), (0.4, 1.6), (0.5, None)], 1.4)
    assert (adv['lead_max'], adv['recommend'], adv['first_fail']) == (0.3, 0.2, 0.4)
    assert '1.6' in adv['lines'][1]
    adv = speed_advice([(0.2, None), (0.3, None)], 1.4)
    assert adv['lead_max'] is None and adv['recommend'] is None and '太短' in adv['reason']
    adv = speed_advice([(0.2, 1.8)], 1.4)
    assert adv['lead_max'] is None and '1.8' in adv['reason']
    assert speed_advice([(0.2, 1.0)], 1.4)['recommend'] == 0.2       # 只有一級：沒有餘裕可以留


def test_lead_route_is_written_next_to_the_centerline_with_the_same_direction(tmp_path):
    """反方向建的資產：前車路線要寫在 _centerline_reversed.csv 旁邊（前車找的是它自己中心線的 *_overtake.csv）。
    以前一律寫 _centerline_overtake.csv：反方向的路線蓋掉正方向的檔，前車拿到會逆向行駛。"""
    from car_overtake import refline
    track = lanes(wide_on_first_straight)
    xy = sample(np.arange(0.0, LENGTH, 0.05))[0]
    write = lambda name, pts: (tmp_path / name).write_text(        # noqa: E731
        'x,y\n' + ''.join(f'{x},{y}\n' for x, y in pts))
    write('m_centerline.csv', xy)
    write('m_centerline_reversed.csv', xy[::-1])
    assert refline.overtake_csv_for(str(tmp_path), 'm', track).endswith('m_centerline_overtake.csv')

    def backwards(q):
        p, t, h, k = sample(-np.asarray(q, float))
        return p, -t, h + np.pi, -k
    reverse = LaneMap(backwards, LENGTH, -np.full(10, 0.3), np.full(10, 0.3), LENGTH / 10, inset=0.0)
    assert refline.overtake_csv_for(str(tmp_path), 'm', reverse).endswith('m_centerline_reversed_overtake.csv')
    (tmp_path / 'm_centerline_reversed.csv').unlink()
    try:
        refline.overtake_csv_for(str(tmp_path), 'm', reverse)
        raise AssertionError('只有反方向的中心線時要報錯，不能匯出')
    except ValueError as exc:
        assert '方向' in str(exc)


# ---- 追蹤誤差修正：左右不同的曲率上限、轉得過去的車道、換道長度、停車路徑 ----
def track_lanes(steer_kappa=None, half=0.6):
    step = 0.01
    w = np.full(int(LENGTH / step), half)
    return LaneMap(sample, LENGTH, -w, w, step, inset=0.0, steer_kappa=steer_kappa)


def test_steer_kappa_does_not_change_room_or_lead_line():
    """左右不同的轉向上限只用在超車道修形：可用空間、前車路線（要跟 refline.py 匯出的一樣）都不變。"""
    m, same = track_lanes((1.2, 0.8)), track_lanes()
    assert m.steer_kappa == (1.2, 0.8) and same.steer_kappa == (1.2, 1.2)
    assert all(np.array_equal(m.room[k], same.room[k]) for k in (1, -1))
    inner = m.inner_limit(1.2, 0.8)                       # 右彎 0.667、上限 0.8：內側最多 (1 - 0.667/0.8)/0.667 = 0.25 m
    assert abs(inner[int(8.0 / m.ds)] - 0.25) < 1e-6 and inner[int(2.0 / m.ds)] > 10.0    # 直線上沒有限制


def test_curvature_of_offset_paths():
    m = track_lanes()
    k = m.curvature(np.zeros(m.n))
    assert abs(k[int(8.0 / m.ds)] + 1 / RADIUS) < 0.01 and abs(k[int(2.0 / m.ds)]) < 1e-6
    inner = m.curvature(np.full(m.n, -0.3))               # 往彎道內側 0.3 m：半徑 1.2
    assert abs(inner[int(8.0 / m.ds)] + 1 / (RADIUS - 0.3)) < 0.01


def test_feasible_lane_removes_kinks_the_car_cannot_steer():
    """彎道裡突然往內收 0.4 m 的車道：右轉上限 0.8 時內側最多 0.25 m，轉折處曲率也遠超過上限；
    修過之後不超過，而且不超出可用空間。"""
    m = track_lanes((1.2, 0.8))
    curve = (m.s > STRAIGHT) & (m.s < STRAIGHT + math.pi * RADIUS)
    table = np.where(curve, 0.4, 0.0)
    assert m.curvature(-table).min() < -2.0
    fixed = m.feasible(-1, table)
    kappa = m.curvature(-fixed)
    assert kappa.min() >= -0.8 - 0.021 and kappa.max() <= 1.2 + 0.021
    assert (fixed <= m.room[-1] + 1e-9).all() and (fixed >= 0.0).all()
    assert abs(fixed[int(8.0 / m.ds)] - 0.25) < 1e-6              # 彎道中間：內側上限
    assert fixed[int(2.0 / m.ds)] == 0.0                           # 離轉折遠的地方不動
    loose = track_lanes()                                          # 上限 1.2：0.4 m 本來就轉得過去，只修轉折
    assert abs(loose.feasible(-1, table)[int(8.0 / m.ds)] - 0.4) < 1e-6


def test_lane_change_is_longer_where_the_curve_uses_up_the_steering():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25, feasible_lane=True)
    straight = sel.blend(0.0, 0, 1.0, 0.2)
    curve = sel.blend(0.0, 0, 8.0, 0.2)                  # 右彎 0.667，上限 1.2：剩 0.53 可以拿來換道
    assert straight == blend_length(0.2)
    assert abs(curve - math.sqrt(6 * 0.2 / (1.2 - 1 / RADIUS))) < 0.02
    off = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25)
    assert off.blend(0.0, 0, 8.0, 0.2) == blend_length(0.2)        # 沒開 feasible_lane：跟以前一樣


def test_stop_path_prefers_a_path_that_brakes_safely():
    calls = []

    def evaluate(xy, speed):
        calls.append((xy, speed))
        return {'a': dict(safe=False, first_rejection_s=0.3, min_pair_clearance_m=0.2),
                'b': dict(safe=True, first_rejection_s=None, min_pair_clearance_m=0.3),
                'c': dict(safe=False, first_rejection_s=0.9, min_pair_clearance_m=0.5)}[xy]

    xy, note = LaneSelector.stop_path(evaluate, ['a', 'c', 'b'])
    assert xy == 'b' and note[0] is True and all(speed == 0.0 for _, speed in calls)
    xy, note = LaneSelector.stop_path(evaluate, ['a', 'c'])      # 都不安全：挑最晚出問題的
    assert xy == 'c' and note[:2] == [False, 0.9]
    calls.clear()
    assert LaneSelector.stop_path(evaluate, ['b', 'a'])[0] == 'b' and len(calls) == 1   # 原本的就安全：不用試別的


def test_stop_check_attaches_the_safest_braking_path():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25, stop_check=True)
    hits = []

    def evaluate(xy, speed, relaxed=False):
        if speed > 0.0:
            return dict(safe=False, reason='predicted_wall_clearance')
        hits.append(xy)
        return dict(safe=len(hits) == 2, first_rejection_s=0.2, min_pair_clearance_m=0.3)   # 只有第二條（參考線）安全

    out = sel(dict(time=0.0, s=1.0, d=0.0, e_psi=0.0, speed=0.8), dict(s=4.0, d=0.0, speed=0.3, gap=3.0), evaluate)
    assert out['speed'] == 0.0 and out['info']['stop_path'][0] is True
    assert out['xy'] is hits[1]


def test_feasible_lane_and_stop_check_still_pass_a_steady_lead():
    sel = LaneSelector(lanes(wide_on_first_straight), 1.0, lead_bay=0.25, feasible_lane=True, stop_check=True)
    modes, _, gap = drive(sel, 0.3, 40.0, lead_s=LENGTH - 6.0)
    assert sel.completed_passes >= 1 and gap < -1.0
    assert not {'yield', 'pass_wait'} & set(modes)
