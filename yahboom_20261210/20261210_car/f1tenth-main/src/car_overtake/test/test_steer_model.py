"""python3 -m pytest -q test/test_steer_model.py   （不需要 ROS）

預測用的實車轉向模型：舵機中位 trim -> 左右的增益與最大角（SteerMap）、指令延遲 + 舵機一階延遲（SteerResponse）。
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from car_overtake.steering import SteerMap, SteerResponse  # noqa: E402


def test_centered_trim_is_symmetric_and_ideal():
    m = SteerMap(0.5)
    assert m.gain_left == pytest.approx(1.0) and m.gain_right == pytest.approx(1.0)
    assert m(0.2) == pytest.approx(0.2) and m(-0.2) == pytest.approx(-0.2)
    assert m(1.0) == pytest.approx(0.42) and m(-1.0) == pytest.approx(-0.42)


def test_off_center_trim_makes_right_turns_weaker_and_shorter():
    """trim 0.55、橋接器端點 0.15 / 0.85：右轉只剩 0.30 個舵機單位 -> 0.86 倍、最多 0.36 rad；左轉 1.14 倍、最多 0.42。"""
    m = SteerMap(0.55)
    assert m.gain_right == pytest.approx(0.30 / 0.35) and m.gain_left == pytest.approx(0.40 / 0.35)
    assert m(-0.42) == pytest.approx(-0.36) and m(-1.0) == pytest.approx(-0.36)
    assert m(0.42) == pytest.approx(0.42)                    # 左邊被機構上限截住
    assert m(-0.2) == pytest.approx(-0.2 * 0.30 / 0.35)
    left, right = m.kappa_max(0.33)
    assert right == pytest.approx(math.tan(0.36) / 0.33) and left == pytest.approx(math.tan(0.42) / 0.33)
    assert right < left                                       # 順時針賽道（一直右轉）轉不了那麼急
    ideal = SteerMap(0.55, ideal=True)
    assert ideal(-0.3) == pytest.approx(-0.3) and ideal.max_right == pytest.approx(0.42)


def test_invalid_servo_parameters_are_rejected():
    with pytest.raises(ValueError):
        SteerMap(0.9)                                         # 中位在端點外面
    with pytest.raises(ValueError):
        SteerMap(0.5, span=0.0)


def test_response_delays_one_period_then_follows_first_order_lag():
    r = SteerResponse(None, delay_steps=1, tau=0.06, held=0.0, angle=0.0)
    assert r(0.3) == pytest.approx(0.0)                       # 這一步送出的還是上一個指令
    a = r(0.3)
    assert a == pytest.approx(0.3 * (1 - math.exp(-0.05 / 0.06)))
    for _ in range(20):
        a = r(0.3)
    assert a == pytest.approx(0.3, abs=1e-3)


def test_response_without_delay_or_lag_is_the_old_model():
    r = SteerResponse(None)
    assert r(0.25) == pytest.approx(0.25) and r(-0.1) == pytest.approx(-0.1)


def test_response_applies_the_steering_map():
    r = SteerResponse(SteerMap(0.55), held=-0.42, angle=-0.36)
    assert r(-0.42) == pytest.approx(-0.36)                   # 右轉打到底：實際只有 0.36
    assert r(0.2) == pytest.approx(0.2 * 0.40 / 0.35)
