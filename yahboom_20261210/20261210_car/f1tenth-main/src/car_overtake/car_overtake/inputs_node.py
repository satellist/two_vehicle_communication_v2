"""overtake_inputs：把車上資料和雙車通訊轉成 overtaking_ros2 需要的三個輸入。

    /overtaking/input/ego_odom       nav_msgs/Odometry    自車：TF map->base_link + 車速 + 偏航角速度
    /overtaking/input/opponent_odom  nav_msgs/Odometry    對手：雙車通訊 /v2v/opponent，外插到同一個時間點
    /overtaking/input/steering       SteeringState        自車轉向：由 /drive 指令估計（見 steering.py）

為什麼要「同一個時間戳」：
    relative_state 只接受兩車時間差 <= 30 ms、年齡 <= 150 ms 的資料對。
    對手資料經過無線傳輸（30 Hz、單程約 10 ms），兩台車也沒有對時，直接轉發很容易超過 30 ms。
    這裡每 20 ms 以「現在」為時間點，把對手位置用它的速度外插到現在，三個輸入用同一個 stamp 發出，
    時間差永遠是 0；外插的時間（資料年齡）超過 opponent_max_age 就不發，讓下游判斷為對手遺失。

車速來源（依序）：/odom（有開 vesc_to_odom 時）-> /sensors/core 的 ERPM / speed_to_erpm_gain。
    這台車預設只開 vesc_driver，沒有 /odom，所以實際上用的是 /sensors/core（前進時 ERPM 為正）。
偏航角速度來源：imu_topic 有設定就用陀螺儀 z 軸；否則用運動學 v·tan(轉角估計)/軸距。
    （vesc_to_odom 的 angular.z 在 use_servo_cmd_to_calc_angular_velocity=false 時永遠是 0，不能用）

所有輸入過期時都「不發」該輸入（不是發 0），下游會因資料遺失輸出 STOP。
"""
import json
import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from overtaking_msgs.msg import SteeringState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String
import tf2_ros

from .steering import DRIVE_STEERING_SIGN, SteeringEstimator

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:      # 沒有 vesc_msgs 時只能用 /odom
    VescStateStamped = None


def quat_from_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def extrapolate(x, y, yaw, v, dt):
    """等速直線外插 dt 秒（dt 很短，<= 0.15 s）。"""
    return x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)


def extrapolate_turn(x, y, yaw, v, w, dt):
    """等轉率外插 dt 秒（w = 偏航角速度 rad/s；w 很小時就是等速直線）。回傳 (x, y, yaw)。
    彎道上直線外插會把車身中心往彎道外偏（0.6 m/s、R 0.63 m、外插 0.12 s 約 2 cm），車頭方向也是舊的。"""
    if abs(w) < 1e-3:
        x2, y2 = extrapolate(x, y, yaw, v, dt)
        return x2, y2, yaw
    yaw2 = yaw + w * dt
    return (x + v / w * (math.sin(yaw2) - math.sin(yaw)),
            y - v / w * (math.cos(yaw2) - math.cos(yaw)), yaw2)


class OvertakeInputs(Node):
    def __init__(self):
        super().__init__('overtake_inputs')
        p = self.declare_parameter
        p('rate_hz', 50.0)
        p('map_frame', 'map')
        p('base_frame', 'base_link')
        p('opponent_frame', 'opponent/base_link')
        p('odom_topic', '/odom')                # 有開 vesc_to_odom 時優先用（twist.linear.x）
        p('core_topic', '/sensors/core')         # 沒有 /odom 時：VESC 狀態的 ERPM
        p('speed_to_erpm_gain', 4532.8)          # 跟 drive_to_vesc_bridge 一致（11-19 校正）
        p('wheelbase', 0.33)
        p('imu_topic', '')                       # 有 IMU 時填 /sensors/imu/raw 之類，偏航角速度改用陀螺儀
        p('drive_topic', '/drive')               # 實際送到車上的指令（仲裁之後）
        p('drive_steering_sign', DRIVE_STEERING_SIGN)   # /drive 的轉向轉回演算法座標（左轉為正）
        p('opponent_topic', '/v2v/opponent')
        p('ego_out', '/overtaking/input/ego_odom')
        p('opponent_out', '/overtaking/input/opponent_odom')
        p('steering_out', '/overtaking/input/steering')
        p('pose_max_age', 0.15)                  # TF 太舊就不發 ego
        p('speed_max_age', 0.2)                  # /odom 太舊就不發 ego
        p('opponent_max_age', 0.15)              # 對手資料外插上限（秒）。30 Hz 下 0.12 只容許連掉 1 包；
                                                 # 0.15 容許連掉 2 包，等轉率外插後多出的誤差 < 1 cm
        p('max_steering', 0.42)
        p('servo_tau', 0.06)                     # 舵機一階延遲（估計值，實車要校正）
        p('servo_dead_time', 0.02)               # 舵機死區時間（估計值）
        # 演算法把位置當成「車身幾何中心」，TF 的 base_link 是後輪軸中心：往車頭方向平移這段距離
        p('ego_center_offset', 0.17)             # 後輪軸 -> 車身中心（m）
        p('opponent_center_offset', 0.17)        # 對方送來的位置 -> 它的車身中心（m）。兩台車一樣大、定位點都在後輪軸：跟本車一樣 0.17

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.opp_frame = g('opponent_frame')
        self.pose_max_age, self.speed_max_age = g('pose_max_age'), g('speed_max_age')
        self.opp_max_age = g('opponent_max_age')
        self.steer = SteeringEstimator(g('max_steering'), g('servo_tau'), g('servo_dead_time'))
        self.erpm_gain = float(g('speed_to_erpm_gain'))
        self.wheelbase = float(g('wheelbase'))
        self.max_steering = float(g('max_steering'))
        self.ego_offset = float(g('ego_center_offset'))
        self.opp_offset = float(g('opponent_center_offset'))
        if not all(-0.5 <= v <= 0.5 for v in (self.ego_offset, self.opp_offset)):
            raise ValueError('center_offset 必須在 ±0.5 m 以內')
        self.steer_sign = -1.0 if float(g('drive_steering_sign')) < 0 else 1.0
        self.map_mismatch = False
        self.core_v = None            # (前向速度, monotonic) 由 ERPM 換算
        self.speed_src = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.v = None                 # (前向速度, 偏航角速度, monotonic 時間)
        self.gyro_z = None            # (偏航角速度, monotonic 時間)
        self.opp = None               # (dict, monotonic 收到時間)
        self.opp_w = 0.0              # 對手偏航角速度（相鄰兩包的 yaw 差分，平滑過），rad/s
        self.opp_last = None          # (取樣時間 monotonic, yaw)
        self.opp_reverse_warned = False
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        if VescStateStamped is not None:
            self.create_subscription(VescStateStamped, g('core_topic'), self.on_core, 10)
        if g('imu_topic'):
            self.create_subscription(Imu, g('imu_topic'), self.on_imu, 10)
        self.create_subscription(AckermannDriveStamped, g('drive_topic'), self.on_drive, 10)
        self.create_subscription(String, g('opponent_topic'), self.on_opponent, 10)

        self.pub_ego = self.create_publisher(Odometry, g('ego_out'), 10)
        self.pub_opp = self.create_publisher(Odometry, g('opponent_out'), 10)
        self.pub_steer = self.create_publisher(SteeringState, g('steering_out'), 10)
        self.missing = set()
        self.create_timer(1.0 / float(g('rate_hz')), self.tick)
        self.get_logger().info('overtake_inputs 啟動：ego / opponent / steering 以同一個時間戳發布')

    # ---------------- 收資料 ----------------
    def on_odom(self, msg):
        self.v = (msg.twist.twist.linear.x, msg.twist.twist.angular.z, time.monotonic())

    def on_core(self, msg):
        self.core_v = (msg.state.speed / self.erpm_gain, time.monotonic())

    def on_imu(self, msg):
        self.gyro_z = (msg.angular_velocity.z, time.monotonic())

    def on_drive(self, msg):
        self.steer.command(time.monotonic(), self.steer_sign * msg.drive.steering_angle)

    def on_opponent(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        # 兩台載入的地圖不同（car_v2v 比對 .pbstream 指紋）：對方的座標不能用，當作沒有對手資料
        mismatch = d.get('map_match') is False
        if mismatch != self.map_mismatch:
            self.map_mismatch = mismatch
            if mismatch:
                self.get_logger().error('對方的地圖跟本車不同，不使用對方的位置（超車會停止）')
            else:
                self.get_logger().info('對方的地圖跟本車一致')
        if mismatch:
            return
        if not (d.get('pose_valid') and d.get('speed_valid')):
            return
        if d['v'] < -0.05:
            # 前車不會倒車：負的車速是對方 speed_to_erpm_gain 正負號設錯。往後外插、又當成停車，比沒有資料更危險
            if not self.opp_reverse_warned:
                self.get_logger().error(f'對方回報的車速是負的（{d["v"]:.2f} m/s），檢查前車的 speed_to_erpm_gain 正負號；'
                                        '不使用對方的位置')
                self.opp_reverse_warned = True
            return
        mono = time.monotonic()
        t_s = mono - d.get('age_ms', 0.0) / 1000.0        # 這筆位置在本機時鐘上的取樣時間
        dt = None if self.opp_last is None else t_s - self.opp_last[0]
        if dt is None or dt >= 0.3:
            w = 0.0
        elif dt > 0.01:
            dyaw = math.atan2(math.sin(d['yaw'] - self.opp_last[1]), math.cos(d['yaw'] - self.opp_last[1]))
            w = 0.5 * self.opp_w + 0.5 * dyaw / dt
        else:
            w = self.opp_w
        w_max = abs(d['v']) * math.tan(self.max_steering) / self.wheelbase + 0.2
        self.opp_w = max(-w_max, min(w_max, w))
        self.opp_last = (t_s, d['yaw'])
        self.opp = (d, mono)

    # ---------------- 發布 ----------------
    def ego_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        stamp = Time.from_msg(tf.header.stamp)
        age = 0.0
        if stamp.nanoseconds:   # 固定 TF（時間戳 0）視為有效
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if age > self.pose_max_age:
                return None
        t = tf.transform
        return t.translation.x, t.translation.y, yaw_from_quat(t.rotation), max(0.0, age)

    def _report(self, name, ok):
        if ok and name in self.missing:
            self.missing.discard(name)
            self.get_logger().info(f'{name} 恢復')
        elif not ok and name not in self.missing:
            self.missing.add(name)
            self.get_logger().warn(f'{name} 沒有資料或過期，暫停發布（下游會停車）')

    @staticmethod
    def odom(stamp, frame, child, x, y, yaw, vx, wz):
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = frame
        m.child_frame_id = child
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = quat_from_yaw(yaw)
        m.twist.twist.linear.x = float(vx)
        m.twist.twist.linear.y = 0.0      # 沒有側向速度量測；低速時側滑角近似 0
        m.twist.twist.angular.z = float(wz)
        return m

    def tick(self):
        mono = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        # 自車
        pose = self.ego_pose()
        vx, src = None, None
        if self.v is not None and mono - self.v[2] <= self.speed_max_age:
            vx, src = self.v[0], '/odom'
        elif self.core_v is not None and mono - self.core_v[1] <= self.speed_max_age:
            vx, src = self.core_v[0], '/sensors/core（ERPM）'
        if src != self.speed_src and src is not None:
            self.get_logger().info(f'自車速度來源：{src}')
        self.speed_src = src
        self._report('自車定位 TF', pose is not None)
        self._report('自車速度（/odom 或 /sensors/core）', vx is not None)
        if pose is not None and vx is not None:
            if self.gyro_z is not None and mono - self.gyro_z[1] <= self.speed_max_age:
                wz = self.gyro_z[0]
            else:   # 運動學：v·tan(估計轉角)/軸距
                wz = vx * math.tan(self.steer.measured(mono)) / self.wheelbase
            # 定位 TF 是 age 秒前的位置，發出去的時間戳卻是「現在」：跟前車一樣用車速、轉率推到現在
            # （不推的話，TF 慢 0.1 秒、車速 1.4 m/s 時，後車以為自己比實際位置落後 14 cm）
            x, y, yaw, age = pose
            x, y, yaw = extrapolate_turn(x, y, yaw, max(vx, 0.0), wz, age)
            x, y = x + self.ego_offset * math.cos(yaw), y + self.ego_offset * math.sin(yaw)
            self.pub_ego.publish(self.odom(stamp, self.map_frame, self.base_frame, x, y, yaw, max(vx, 0.0), wz))

            # 轉向（跟 ego 同一個時間戳）
            s = SteeringState()
            s.header.stamp = stamp
            s.header.frame_id = self.base_frame
            s.measured_angle_rad = float(self.steer.measured(mono))
            s.held_command_rad = float(self.steer.cmd_at(mono))
            s.delay_buffer_rad = [float(a) for a in self.steer.delay_buffer(mono)]
            s.phase_ticks = self.steer.phase_ticks(mono)
            self.pub_steer.publish(s)

        # 對手：外插到現在
        opp_ok = False
        if self.opp is not None:
            d, t_rx = self.opp
            age = (mono - t_rx) + d.get('age_ms', 0.0) / 1000.0
            if age <= self.opp_max_age:
                x, y, yaw = extrapolate_turn(d['x'], d['y'], d['yaw'], d['v'], self.opp_w, age)
                x += self.opp_offset * math.cos(yaw)
                y += self.opp_offset * math.sin(yaw)
                self.pub_opp.publish(self.odom(stamp, self.map_frame, self.opp_frame, x, y, yaw,
                                               max(d['v'], 0.0), 0.0))
                opp_ok = True
        self._report('對手資料 /v2v/opponent', opp_ok)


def main(args=None):
    rclpy.init(args=args)
    node = OvertakeInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
