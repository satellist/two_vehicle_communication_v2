"""轉向回授估計：車上沒有轉角感測器，用「送給舵機的指令」估計實際前輪角。

overtaking_ros2 的決策需要 SteeringState（實際轉角、保持中的指令、最近兩個 10 ms 的延遲輸入、
50 ms 控制週期內的相位）。缺少就一律輸出 STOP。這裡用：

    實際轉角 = 指令 經過「死區時間 dead_time」再經過「一階延遲 tau」

dead_time、tau 是估計值，實車要用影片或轉角量測校正（README 有方法）。
"""
import bisect
import math

# /drive 的轉向正負號，相對於超車演算法（左轉為正）。
# 這台車的 /drive 是「正值 = 往右打」：drive_to_vesc_bridge 把正值換成比中位大的 servo（右），
# 一般自走的 Pure Pursuit 也是送出 -steering。所以超車演算法的輸出送到 /drive 前要乘 -1，
# 從 /drive 讀回來估計轉角時也要乘 -1 轉回演算法的座標。
# 如果哪天把 drive_to_vesc_bridge 改成「左轉為正」，這裡改成 +1.0。
DRIVE_STEERING_SIGN = -1.0

TICK_S = 0.01          # overtaking 預測器的模型步長
PERIOD_TICKS = 5       # 50 ms 控制週期 = 5 個模型步


class SteerMap:
    """轉向指令（演算法座標，左轉為正，rad）-> 前輪實際轉角。

    drive_to_vesc_bridge 把指令依「指令 / max_steering」的比例對應到「中位 -> 端點」的舵機行程，
    左右兩側各用自己的行程（中位 trim 不在 0.5 時兩側不一樣長）：
        右轉：servo = center + ratio × (right_end - center)；左轉：servo = center - ratio × (center - left_end)
    舵機本身是線性的：離中位 span 個舵機單位 = steer_max 弧度（sim/world.py 的 CarParams 也是這個模型）。
    所以 trim 0.55 時：右轉實際只有指令的 (0.85-0.55)/0.35 = 0.86 倍、最多 0.36 rad；左轉 1.14 倍、最多 0.42 rad。
    （span、steer_max 是估計值，實車要量：舵機打到底時前輪實際幾度、左右各一次）
    ideal=True：當成「指令 = 實際」（舊的假設）。
    """

    def __init__(self, center=0.5, left_end=0.15, right_end=0.85, bridge_max=0.42, span=0.35, steer_max=0.42,
                 ideal=False):
        if not (0.0 <= left_end < center < right_end <= 1.0 and bridge_max > 0 and span > 0 and steer_max > 0):
            raise ValueError('舵機參數不合理：要 0 <= left_end < center < right_end <= 1，其餘 > 0')
        if ideal:
            self.gain_left = self.gain_right = 1.0
            self.max_left = self.max_right = min(steer_max, bridge_max)
        else:
            self.gain_left = (center - left_end) / span * steer_max / bridge_max
            self.gain_right = (right_end - center) / span * steer_max / bridge_max
            self.max_left = min(steer_max, bridge_max * self.gain_left)
            self.max_right = min(steer_max, bridge_max * self.gain_right)

    def __call__(self, angle):
        if angle >= 0.0:
            return min(self.max_left, angle * self.gain_left)
        return max(-self.max_right, angle * self.gain_right)

    def kappa_max(self, wheelbase, factor=1.0):
        """(左轉, 右轉) 最大曲率 1/m。"""
        return (factor * math.tan(self.max_left) / wheelbase, factor * math.tan(self.max_right) / wheelbase)


class SteerResponse:
    """預測用：Pure Pursuit 每個控制週期（period）算出的指令 -> 前輪實際轉到的角度。

    指令先延遲 delay_steps 個週期（overtake_supervisor 20 Hz 轉發 + TF 年齡），經過轉向對應 steer_map（見 SteerMap），
    再經過舵機一階延遲 tau（跟 SteeringEstimator 同一個值）。held：開始時保持中的指令；angle：開始時的實際轉角。
    """

    def __init__(self, steer_map=None, delay_steps=0, tau=0.0, period=0.05, held=0.0, angle=0.0):
        self.steer_map = steer_map
        self.queue = [float(held)] * (int(delay_steps) + 1)
        self.angle = float(angle)
        self.alpha = 1.0 - math.exp(-period / tau) if tau > 0 else 1.0

    def __call__(self, command):
        self.queue = [float(command)] + self.queue[:-1]
        target = self.queue[-1]
        if self.steer_map is not None:
            target = self.steer_map(target)
        self.angle += (target - self.angle) * self.alpha
        return self.angle


class SteeringEstimator:
    def __init__(self, max_angle=0.42, tau=0.06, dead_time=0.02, history_s=1.0):
        if not (max_angle > 0 and tau > 0 and dead_time >= 0):
            raise ValueError('max_angle、tau 必須 > 0，dead_time 必須 >= 0')
        self.max_angle = max_angle
        self.tau = tau
        self.dead_time = dead_time
        self.history_s = history_s
        self.t = []          # 指令時間（秒，單調遞增）
        self.cmd = []        # 對應的前輪角指令（rad，已限幅）
        self.angle = 0.0     # 估計的實際轉角
        self.angle_t = None  # 上次更新估計的時間

    def clip(self, a):
        return max(-self.max_angle, min(self.max_angle, a))

    def command(self, t, angle):
        """收到一筆送到車上的轉向指令（/drive.steering_angle）。"""
        if not math.isfinite(angle):
            return
        if self.t and t < self.t[-1]:
            return                      # 時間倒退的舊訊息不收
        self.t.append(t)
        self.cmd.append(self.clip(angle))
        cut = bisect.bisect_left(self.t, t - self.history_s)
        if cut > 1:                     # 至少留一筆在視窗外，cmd_at() 才查得到視窗開頭的值
            del self.t[:cut - 1]
            del self.cmd[:cut - 1]

    def cmd_at(self, t):
        """時間 t 當下生效的指令（之前最後一筆；沒有就 0）。"""
        i = bisect.bisect_right(self.t, t) - 1
        return self.cmd[i] if i >= 0 else 0.0

    def last_command_time(self):
        return self.t[-1] if self.t else None

    def measured(self, t):
        """更新並回傳 t 時刻的估計轉角（一階延遲，對延遲後的指令做積分）。"""
        if self.angle_t is None:
            self.angle_t = t
            self.angle = self.cmd_at(t - self.dead_time)
            return self.angle
        dt = t - self.angle_t
        if dt <= 0:
            return self.angle
        # 以 TICK_S 分段積分，期間指令可能改變
        k = self.angle_t
        while k < t:
            step = min(TICK_S, t - k)
            target = self.cmd_at(k + step - self.dead_time)
            self.angle += (target - self.angle) * (1.0 - math.exp(-step / self.tau))
            k += step
        self.angle_t = t
        return self.angle

    def delay_buffer(self, t):
        """最近兩個 10 ms 模型步的延遲輸入（新到舊）。"""
        return [self.cmd_at(t - TICK_S), self.cmd_at(t - 2 * TICK_S)]

    def phase_ticks(self, t):
        """距離上一筆控制指令經過了幾個完整的 10 ms 模型步（0..4）。"""
        last = self.last_command_time()
        if last is None:
            return 0
        return max(0, min(PERIOD_TICKS - 1, int((t - last) / TICK_S)))
