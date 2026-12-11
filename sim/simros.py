"""simros：不需要安裝 ROS 2 的 rclpy 替身 + 離散事件模擬引擎。

用途：在任何有 Python + numpy/scipy/numba 的電腦上，直接執行兩台車「真正的」節點程式和 launch 檔
（car_v2v、car_lead、car_overtake、overtaking_ros2、car_control …），用模擬時間跑閉迴路測試。

跟真的 ROS 2 一樣的地方（為了抓出上車才會出現的錯誤）：
  - 每個節點是獨立的「行程」：自己的忙碌時間、訂閱佇列深度、計時器不會重疊
  - 訊息欄位型別檢查跟 rclpy 一樣嚴格（float 欄位給 int 會丟 AssertionError）
  - 參數覆寫的型別必須跟宣告的預設值相同（launch 給錯型別，真的節點會起不來）
  - TRANSIENT_LOCAL（地圖資產）會補發給後來才訂閱的節點
  - 兩台車各有自己的 topic 空間（= 不同的 ROS_DOMAIN_ID）和不同步的時鐘
  - launch 檔是真的被執行的（DeclareLaunchArgument / OpaqueFunction / Node / remap / 參數檔）

不模擬的：DDS 掉包、服務、動作、生命週期節點。
"""
import ast
import collections
import copy
import heapq
import importlib
import importlib.util
import itertools
import math
import os
import random
import re
import sys
import time as _time
import types

import yaml

_REAL_MONOTONIC = _time.monotonic
_REAL_PERF = _time.perf_counter
_CURRENT_CARS = []      # 這次模擬建立的車（CarCode）
_ACTIVE = None          # 目前 sys.modules 裡放的是哪一台車的套件

# ====================================================================================
# 訊息
# ====================================================================================
_INT_RANGE = {'int8': (-128, 127), 'uint8': (0, 255), 'byte': (0, 255), 'char': (0, 255),
              'int16': (-32768, 32767), 'uint16': (0, 65535),
              'int32': (-2**31, 2**31 - 1), 'uint32': (0, 2**32 - 1),
              'int64': (-2**63, 2**63 - 1), 'uint64': (0, 2**64 - 1)}
_FLOATS = ('float32', 'float64')
REGISTRY = {}       # 'pkg/Name' -> class


def _default(typ, arr):
    if arr is not None:
        if arr < 0:
            return []
        return [_default(typ, None) for _ in range(arr)]
    if typ == 'bool':
        return False
    if typ == 'string':
        return ''
    if typ in _FLOATS:
        return 0.0
    if typ in _INT_RANGE:
        return 0
    return REGISTRY[typ]()


def _check(cls, name, typ, arr, value):
    """跟 rclpy 產生的訊息類別一樣的型別檢查。"""
    def bad(why):
        raise AssertionError(f"{cls.__name__}.{name}：{why}（給的是 {type(value).__name__}: {value!r:.60}）")
    if arr is not None:
        if isinstance(value, (str, bytes)) or not hasattr(value, '__len__'):
            bad(f'要是 {typ} 的序列')
        if arr >= 0 and len(value) != arr:
            bad(f'長度要是 {arr}')
        if type(value).__module__ == 'numpy':
            return value
        value = list(value)
        for v in value:
            _check(cls, name + '[]', typ, None, v)
        return value
    if typ == 'bool':
        if not isinstance(value, bool):
            bad('要是 bool')
    elif typ == 'string':
        if not isinstance(value, str):
            bad('要是 str')
    elif typ in _FLOATS:
        if not isinstance(value, float):
            bad('要是 float（rclpy 不接受 int / numpy.float32）')
    elif typ in _INT_RANGE:
        if not isinstance(value, int):
            bad('要是 int')
        lo, hi = _INT_RANGE[typ]
        if not lo <= value <= hi:
            bad(f'超出 {typ} 範圍')
    else:
        if not isinstance(value, REGISTRY[typ]):
            bad(f'要是 {typ}')
    return value


class Msg:
    _fields = ()
    _type = ''

    def __init__(self, **kw):
        d = object.__getattribute__(self, '__dict__')
        for name, typ, arr, default in self._fields:
            d[name] = copy.copy(default) if default is not None and arr is None else _default(typ, arr)
        for k, v in kw.items():
            setattr(self, k, v)

    def __setattr__(self, key, value):
        spec = self._fmap.get(key)
        if spec is None:
            raise AttributeError(f"'{type(self).__name__}' 沒有欄位 '{key}'")
        self.__dict__[key] = _check(type(self), key, spec[0], spec[1], value)

    def __eq__(self, other):
        if type(other) is not type(self):
            return False
        for name, _, _, _ in self._fields:
            a, b = self.__dict__[name], other.__dict__[name]
            if type(a).__module__ == 'numpy' or type(b).__module__ == 'numpy':
                if list(a) != list(b):
                    return False
            elif a != b:
                return False
        return True

    def __ne__(self, other):
        return not self.__eq__(other)

    __hash__ = None

    def __repr__(self):
        body = ', '.join(f'{n}={self.__dict__[n]!r:.40}' for n, _, _, _ in self._fields)
        return f'{self._type}({body})'


def define_msg(pkg, name, spec):
    fields, consts = [], {}
    for line in spec.splitlines():
        line = line.split('#')[0].strip()
        if not line:
            continue
        typ, rest = line.split(None, 1)
        if '=' in rest:
            cname, val = rest.split('=', 1)
            consts[cname.strip()] = ast.literal_eval(val.strip())
            continue
        parts = rest.split()
        fname = parts[0]
        default = ast.literal_eval(parts[1]) if len(parts) > 1 else None
        arr = None
        m = re.match(r'(.+)\[(\d*)\]$', typ)
        if m:
            typ, arr = m.group(1), (int(m.group(2)) if m.group(2) else -1)
        if typ not in _INT_RANGE and typ not in _FLOATS and typ not in ('bool', 'string'):
            if typ == 'Header':
                typ = 'std_msgs/Header'
            elif '/' not in typ:
                typ = f'{pkg}/{typ}'
        fields.append((fname, typ, arr, default))
    cls = type(name, (Msg,), dict(consts, _fields=tuple(fields), _type=f'{pkg}/{name}',
                                  _fmap={f[0]: (f[1], f[2]) for f in fields}, __module__=f'{pkg}.msg'))
    REGISTRY[f'{pkg}/{name}'] = cls
    return cls


_V3 = 'float64 x\nfloat64 y\nfloat64 z'
_STD_MSGS = [
    ('builtin_interfaces', 'Time', 'int32 sec\nuint32 nanosec'),
    ('builtin_interfaces', 'Duration', 'int32 sec\nuint32 nanosec'),
    ('std_msgs', 'Header', 'builtin_interfaces/Time stamp\nstring frame_id'),
    ('std_msgs', 'Bool', 'bool data'), ('std_msgs', 'String', 'string data'),
    ('std_msgs', 'UInt8', 'uint8 data'), ('std_msgs', 'Float32', 'float32 data'),
    ('std_msgs', 'Float64', 'float64 data'), ('std_msgs', 'Int32', 'int32 data'),
    ('std_msgs', 'ColorRGBA', 'float32 r\nfloat32 g\nfloat32 b\nfloat32 a'),
    ('geometry_msgs', 'Point', _V3), ('geometry_msgs', 'Vector3', _V3),
    ('geometry_msgs', 'Quaternion', 'float64 x\nfloat64 y\nfloat64 z\nfloat64 w 1.0'),
    ('geometry_msgs', 'Pose', 'Point position\nQuaternion orientation'),
    ('geometry_msgs', 'PoseStamped', 'Header header\nPose pose'),
    ('geometry_msgs', 'Pose2D', 'float64 x\nfloat64 y\nfloat64 theta'),
    ('geometry_msgs', 'Twist', 'Vector3 linear\nVector3 angular'),
    ('geometry_msgs', 'PoseWithCovariance', 'Pose pose\nfloat64[36] covariance'),
    ('geometry_msgs', 'TwistWithCovariance', 'Twist twist\nfloat64[36] covariance'),
    ('geometry_msgs', 'PoseWithCovarianceStamped', 'Header header\nPoseWithCovariance pose'),
    ('geometry_msgs', 'Transform', 'Vector3 translation\nQuaternion rotation'),
    ('geometry_msgs', 'TransformStamped', 'Header header\nstring child_frame_id\nTransform transform'),
    ('nav_msgs', 'Odometry', 'Header header\nstring child_frame_id\n'
                             'geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist'),
    ('sensor_msgs', 'LaserScan', 'Header header\nfloat32 angle_min\nfloat32 angle_max\nfloat32 angle_increment\n'
                                 'float32 time_increment\nfloat32 scan_time\nfloat32 range_min\nfloat32 range_max\n'
                                 'float32[] ranges\nfloat32[] intensities'),
    ('sensor_msgs', 'Imu', 'Header header\ngeometry_msgs/Quaternion orientation\n'
                           'geometry_msgs/Vector3 angular_velocity\ngeometry_msgs/Vector3 linear_acceleration'),
    ('ackermann_msgs', 'AckermannDrive', 'float32 steering_angle\nfloat32 steering_angle_velocity\n'
                                         'float32 speed\nfloat32 acceleration\nfloat32 jerk'),
    ('ackermann_msgs', 'AckermannDriveStamped', 'Header header\nAckermannDrive drive'),
    ('visualization_msgs', 'Marker',
     'uint8 ARROW=0\nuint8 CUBE=1\nuint8 SPHERE=2\nuint8 CYLINDER=3\nuint8 LINE_STRIP=4\nuint8 LINE_LIST=5\n'
     'uint8 CUBE_LIST=6\nuint8 SPHERE_LIST=7\nuint8 POINTS=8\nuint8 TEXT_VIEW_FACING=9\n'
     'uint8 ADD=0\nuint8 MODIFY=0\nuint8 DELETE=2\nuint8 DELETEALL=3\n'
     'Header header\nstring ns\nint32 id\nint32 type\nint32 action\ngeometry_msgs/Pose pose\n'
     'geometry_msgs/Vector3 scale\nstd_msgs/ColorRGBA color\nbuiltin_interfaces/Duration lifetime\n'
     'bool frame_locked\ngeometry_msgs/Point[] points\nstd_msgs/ColorRGBA[] colors\nstring text'),
    ('visualization_msgs', 'MarkerArray', 'Marker[] markers'),
    ('vesc_msgs', 'VescState',
     'float64 temp_fet\nfloat64 temp_motor\nfloat64 current_motor\nfloat64 current_input\nfloat64 avg_id\n'
     'float64 avg_iq\nfloat64 duty_cycle\nfloat64 speed\nfloat64 voltage_input\nfloat64 charge_drawn\n'
     'float64 charge_regen\nfloat64 energy_drawn\nfloat64 energy_regen\nint32 displacement\n'
     'int32 distance_traveled\nint32 fault_code\nfloat64 pid_pos_now\nint32 controller_id'),
    ('vesc_msgs', 'VescStateStamped', 'Header header\nVescState state'),
]


def _module(name):
    m = sys.modules.get(name)
    if m is None:
        m = types.ModuleType(name)
        m.__path__ = []
        sys.modules[name] = m
        if '.' in name:
            parent, child = name.rsplit('.', 1)
            setattr(_module(parent), child, m)
    return m


def register_msg(pkg, name, spec):
    cls = define_msg(pkg, name, spec)
    setattr(_module(f'{pkg}.msg'), name, cls)
    return cls


def register_msg_dir(pkg, msg_dir):
    """讀真正的 .msg 檔（例如 overtaking_msgs），欄位定義跟車上一致。"""
    for fn in sorted(os.listdir(msg_dir)):
        if fn.endswith('.msg'):
            with open(os.path.join(msg_dir, fn), encoding='utf-8') as f:
                register_msg(pkg, fn[:-4], f.read())


# ====================================================================================
# 時間
# ====================================================================================
class Duration:
    def __init__(self, *, seconds=0.0, nanoseconds=0):
        self.nanoseconds = int(round(seconds * 1e9)) + int(nanoseconds)

    def to_msg(self):
        return REGISTRY['builtin_interfaces/Duration'](sec=self.nanoseconds // 10**9,
                                                       nanosec=self.nanoseconds % 10**9)


class Time:
    def __init__(self, *, seconds=0.0, nanoseconds=0, clock_type=None):
        self.nanoseconds = int(round(seconds * 1e9)) + int(nanoseconds)

    @classmethod
    def from_msg(cls, msg, clock_type=None):
        return cls(nanoseconds=msg.sec * 10**9 + msg.nanosec)

    def to_msg(self):
        return REGISTRY['builtin_interfaces/Time'](sec=self.nanoseconds // 10**9,
                                                   nanosec=self.nanoseconds % 10**9)

    def seconds_nanoseconds(self):
        return self.nanoseconds // 10**9, self.nanoseconds % 10**9

    def __sub__(self, other):
        if isinstance(other, Time):
            return Duration(nanoseconds=self.nanoseconds - other.nanoseconds)
        return Time(nanoseconds=self.nanoseconds - other.nanoseconds)

    def __add__(self, other):
        return Time(nanoseconds=self.nanoseconds + other.nanoseconds)

    def __lt__(self, o): return self.nanoseconds < o.nanoseconds
    def __le__(self, o): return self.nanoseconds <= o.nanoseconds
    def __gt__(self, o): return self.nanoseconds > o.nanoseconds
    def __ge__(self, o): return self.nanoseconds >= o.nanoseconds
    def __eq__(self, o): return isinstance(o, Time) and self.nanoseconds == o.nanoseconds
    __hash__ = None


class _Clock:
    def __init__(self, domain):
        self.domain = domain

    def now(self):
        return Time(nanoseconds=SIM.ros_ns(self.domain))


# ====================================================================================
# 模擬引擎
# ====================================================================================
class Domain:
    """一台車 = 一個 ROS_DOMAIN_ID：自己的 topic、TF、時鐘。"""

    def __init__(self, name, ros_epoch, mono_epoch):
        self.name = name
        self.ros_epoch = ros_epoch          # 這台車的系統時間（跟另一台不同步）
        self.mono_epoch = mono_epoch        # 這台車的 time.monotonic()
        self.subs = collections.defaultdict(list)     # topic -> [_Sub]
        self.latched = {}                   # topic -> msg（TRANSIENT_LOCAL）
        self.tf = {}                        # (parent, child) -> TransformStamped
        self.nodes = []
        self.taps = collections.defaultdict(list)     # topic -> [fn(msg)]（世界 / 記錄器，零延遲）
        self.pub_counts = collections.Counter()


class Sim:
    def __init__(self):
        self.reset()

    def reset(self, seed=0):
        if _ACTIVE is not None:
            _ACTIVE.deactivate()
        del _CURRENT_CARS[:]
        self.t = 0.0
        self.offset = 0.0           # 目前這個 callback 已經「花掉」的運算時間
        self.cur = None             # 正在執行 callback 的節點
        self.cur_domain = None
        self.queue = []
        self.counter = itertools.count()
        self.domains = {}
        self.pending_spec = None
        self.drop_publishes = False
        self.logs = []
        self.echo = 'warn'          # 印到螢幕的最低等級：debug/info/warn/error/none
        self.rng = random.Random(seed)
        self.ipc_latency = (0.0003, 0.0007)     # 同一台車內 DDS 傳遞延遲（秒，均勻分布）
        self.callback_cost = 0.0002             # 每個 callback 的基本耗時
        self.errors = []            # callback 裡丟出的例外（節點真的會掛掉）

    # ---- 時間 ----
    def domain(self, name, ros_epoch=1.7e9, mono_epoch=5000.0):
        if name not in self.domains:
            self.domains[name] = Domain(name, ros_epoch, mono_epoch)
        return self.domains[name]

    def ros_ns(self, domain=None):
        d = domain or self.cur_domain
        return int(round(((d.ros_epoch if d else 0.0) + self.t + self.offset) * 1e9))

    def monotonic(self):
        d = self.cur_domain
        return (d.mono_epoch if d else 0.0) + self.t + self.offset

    def spend(self, seconds):
        """目前的 callback 多花了這麼多運算時間（之後讀到的時鐘、發出的訊息都會晚這麼多）。"""
        self.offset += max(0.0, seconds)

    # ---- 事件 ----
    def at(self, t, fn, *args):
        heapq.heappush(self.queue, (t, next(self.counter), fn, args))

    def after(self, dt, fn, *args):
        self.at(self.t + self.offset + dt, fn, *args)

    def every(self, period, fn, start=None, domain=None):
        """世界用的週期事件（不屬於任何節點）。"""
        def fire(t_next):
            self.cur_domain = domain
            fn()
            self.at(t_next + period, fire, t_next + period)
        t0 = self.t + (period if start is None else start)
        self.at(t0, fire, t0)

    def run_until(self, t_end):
        while self.queue and self.queue[0][0] <= t_end:
            t, _, fn, args = heapq.heappop(self.queue)
            self.t, self.offset, self.cur, self.cur_domain = max(self.t, t), 0.0, None, None
            fn(*args)
        self.t, self.offset, self.cur, self.cur_domain = t_end, 0.0, None, None

    # ---- 節點 callback 排程 ----
    def enqueue(self, node, item):
        node._sim_ready.append(item)
        if not node._sim_drain_scheduled:
            node._sim_drain_scheduled = True
            self.at(max(self.t + self.offset, node._sim_busy_until), self._drain, node)

    def _drain(self, node):
        node._sim_drain_scheduled = False
        if node._sim_dead:
            node._sim_ready.clear()
            return
        while node._sim_ready:
            item = node._sim_ready.popleft()
            if item[0] is None:          # 被佇列深度擠掉的舊訊息
                continue
            owner, fn, arg = item
            item[0] = None
            owner._sim_pending -= 1
            self.cur, self.cur_domain, self.offset = node, node._sim_domain, 0.0
            if node._sim_car is not None:
                node._sim_car.activate()
            try:
                fn() if arg is _NOARG else fn(arg)
            except Exception as exc:     # noqa: BLE001  真的節點在這裡就掛了
                import traceback
                self.errors.append((self.t, node.get_name(), repr(exc), traceback.format_exc()))
                node._sim_dead = True
                self.log(node, 'fatal', f'節點因為例外結束：{exc!r}')
                node._sim_ready.clear()
                return
            node._sim_busy_until = self.t + self.offset + self.callback_cost
            self.cur, self.cur_domain, self.offset = None, None, 0.0
            break
        if node._sim_ready and not node._sim_drain_scheduled:
            node._sim_drain_scheduled = True
            self.at(node._sim_busy_until, self._drain, node)

    # ---- 發布 ----
    def publish(self, domain, topic, msg, latch=False):
        if self.drop_publishes:
            return
        domain.pub_counts[topic] += 1
        for tap in domain.taps.get(topic, ()):
            tap(msg)
        if latch:
            domain.latched[topic] = copy.deepcopy(msg)
        subs = domain.subs.get(topic)
        if not subs:
            return
        t_send = self.t + self.offset
        for sub in subs:
            self.at(t_send + self.rng.uniform(*self.ipc_latency), sub.deliver, copy.deepcopy(msg))

    # ---- 日誌 ----
    LEVELS = {'debug': 0, 'info': 1, 'warn': 2, 'error': 3, 'fatal': 4, 'none': 9}

    def log(self, node, level, text):
        name = node.get_name() if node is not None else 'sim'
        dom = node._sim_domain.name if node is not None else '-'
        self.logs.append((self.t + self.offset, dom, name, level, text))
        if self.LEVELS[level] >= self.LEVELS[self.echo]:
            print(f'[{self.t + self.offset:8.3f}] [{dom}/{name}] [{level.upper()}] {text}', flush=True)


SIM = Sim()
_NOARG = object()


class NodeSpec:
    def __init__(self, domain, name=None, namespace='', params=None, remaps=None, car=None):
        self.domain, self.name, self.namespace, self.car = domain, name, namespace, car
        self.params, self.remaps = params or {}, dict(remaps or {})


class _Logger:
    def __init__(self, node):
        self.node = node
        self.last = {}

    def _log(self, level, msg, throttle_duration_sec=None, once=False, skip_first=False, **_):
        key = (level, sys._getframe(2).f_lineno, sys._getframe(2).f_code.co_filename)
        now = SIM.t + SIM.offset
        if once and key in self.last:
            return
        if throttle_duration_sec is not None and key in self.last \
                and now - self.last[key] < throttle_duration_sec:
            return
        self.last[key] = now
        SIM.log(self.node, level, str(msg))

    def debug(self, msg, **kw): self._log('debug', msg, **kw)
    def info(self, msg, **kw): self._log('info', msg, **kw)
    def warn(self, msg, **kw): self._log('warn', msg, **kw)
    def warning(self, msg, **kw): self._log('warn', msg, **kw)
    def error(self, msg, **kw): self._log('error', msg, **kw)
    def fatal(self, msg, **kw): self._log('fatal', msg, **kw)


class _Param:
    def __init__(self, name, value):
        self.name, self.value = name, value


class QoSProfile:
    def __init__(self, depth=10, reliability=None, durability=None, history=None, **_):
        self.depth, self.reliability, self.durability = depth, reliability, durability


class ReliabilityPolicy:
    RELIABLE, BEST_EFFORT = 'reliable', 'best_effort'


class DurabilityPolicy:
    TRANSIENT_LOCAL, VOLATILE = 'transient_local', 'volatile'


qos_profile_sensor_data = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def _depth(qos):
    return max(1, int(qos.depth if isinstance(qos, QoSProfile) else qos))


def _latched(qos):
    return isinstance(qos, QoSProfile) and qos.durability == DurabilityPolicy.TRANSIENT_LOCAL


class _Pub:
    def __init__(self, node, typ, topic, qos):
        self.node, self.typ, self.topic, self.latch = node, typ, topic, _latched(qos)

    def publish(self, msg):
        if not isinstance(msg, self.typ):
            raise TypeError(f'{self.topic} 要發布 {self.typ._type}，卻給了 {type(msg).__name__}')
        SIM.publish(self.node._sim_domain, self.topic, msg, self.latch)

    def get_subscription_count(self):
        return len(self.node._sim_domain.subs.get(self.topic, ()))


class _Sub:
    def __init__(self, node, typ, topic, cb, qos):
        self.node, self.typ, self.topic, self.cb = node, typ, topic, cb
        self.depth = _depth(qos)
        self._sim_pending = 0
        self.items = collections.deque()

    def deliver(self, msg):
        if self.node._sim_dead:
            return
        if not isinstance(msg, self.typ):
            SIM.log(self.node, 'error', f'{self.topic} 型別不符：訂閱 {self.typ._type}，收到 {msg._type}')
            return
        while self.items and self.items[0][0] is None:            # 已經處理過的
            self.items.popleft()
        while self._sim_pending >= self.depth and self.items:     # 佇列滿了：丟最舊的
            old = self.items.popleft()
            if old[0] is not None:
                old[0] = None
                self._sim_pending -= 1
        item = [self, self.cb, msg]
        self.items.append(item)
        self._sim_pending += 1
        SIM.enqueue(self.node, item)


class _Timer:
    def __init__(self, node, period, cb):
        self.node, self.period, self.cb = node, float(period), cb
        self._sim_pending = 0
        self.cancelled = False
        t0 = SIM.t + SIM.offset + self.period
        SIM.at(t0, self._fire, t0)

    def _fire(self, t_sched):
        if self.cancelled or self.node._sim_dead:
            return
        if self._sim_pending == 0:           # 上一次還沒執行就不重複排（跟 rclpy 一樣不會堆積）
            self._sim_pending += 1
            SIM.enqueue(self.node, [self, self.cb, _NOARG])
        SIM.at(t_sched + self.period, self._fire, t_sched + self.period)

    def cancel(self):
        self.cancelled = True

    def reset(self):
        pass


class Node:
    def __init__(self, node_name, *, namespace=None, **_):
        spec = SIM.pending_spec
        if spec is None:
            raise RuntimeError('模擬中的節點要透過 simros.spawn() 建立')
        SIM.pending_spec = None
        self._sim_name = spec.name or node_name
        ns = spec.namespace or namespace or ''
        self._sim_ns = '/' + ns.strip('/') if ns.strip('/') else ''
        self._sim_domain = spec.domain
        self._sim_car = spec.car
        self._sim_overrides = dict(spec.params)
        self._sim_remaps = {self._sim_resolve(k, False): self._sim_resolve(v, False)
                            for k, v in spec.remaps.items()}
        self._sim_params = {}
        self._sim_ready = collections.deque()
        self._sim_drain_scheduled = False
        self._sim_busy_until = 0.0
        self._sim_dead = False
        self._sim_logger = _Logger(self)
        self._sim_clock = _Clock(spec.domain)
        self._sim_pubs, self._sim_subs, self._sim_timers = [], [], []
        spec.domain.nodes.append(self)
        spec.node = self

    # rclpy.Node 的唯讀屬性：節點程式如果拿這些名字當成自己的變數，真的 rclpy 會丟 AttributeError
    publishers = property(lambda self: iter(self._sim_pubs))
    subscriptions = property(lambda self: iter(self._sim_subs))
    timers = property(lambda self: iter(self._sim_timers))
    clients = property(lambda self: iter(()))
    services = property(lambda self: iter(()))
    guards = property(lambda self: iter(()))
    waitables = property(lambda self: iter(()))
    handle = property(lambda self: None)
    context = property(lambda self: None)

    def _sim_resolve(self, topic, remap=True):
        full = topic if topic.startswith('/') else f'{self._sim_ns}/{topic}'
        return self._sim_remaps.get(full, full) if remap else full

    def get_name(self):
        return self._sim_name

    def get_namespace(self):
        return self._sim_ns or '/'

    def get_logger(self):
        return self._sim_logger

    def get_clock(self):
        return self._sim_clock

    def declare_parameter(self, name, value=None, *_, **__):
        if name in self._sim_params:
            raise RuntimeError(f'參數 {name} 重複宣告（rclpy 會丟 ParameterAlreadyDeclaredException）')
        if name in self._sim_overrides:
            ov = self._sim_overrides[name]
            if value is not None and type(ov) is not type(value):
                raise TypeError(
                    f'節點 {self._sim_name} 的參數 {name}：宣告的型別是 {type(value).__name__}（預設 {value!r}），'
                    f'launch / 參數檔給的是 {type(ov).__name__}（{ov!r}）。'
                    f'真的 rclpy 會丟 InvalidParameterTypeException，節點起不來')
            value = ov
        self._sim_params[name] = _Param(name, value)
        return self._sim_params[name]

    def get_parameter(self, name):
        if name not in self._sim_params:
            raise KeyError(f'參數 {name} 沒有宣告（rclpy 會丟 ParameterNotDeclaredException）')
        return self._sim_params[name]

    def has_parameter(self, name):
        return name in self._sim_params

    def create_publisher(self, typ, topic, qos, **_):
        pub = _Pub(self, typ, self._sim_resolve(topic), qos)
        self._sim_pubs.append(pub)
        return pub

    def create_subscription(self, typ, topic, callback, qos, **_):
        sub = _Sub(self, typ, self._sim_resolve(topic), callback, qos)
        self._sim_subs.append(sub)
        self._sim_domain.subs[sub.topic].append(sub)
        if _latched(qos) and sub.topic in self._sim_domain.latched:
            SIM.after(SIM.rng.uniform(*SIM.ipc_latency), sub.deliver,
                      copy.deepcopy(self._sim_domain.latched[sub.topic]))
        return sub

    def create_timer(self, period, callback, **_):
        timer = _Timer(self, period, callback)
        self._sim_timers.append(timer)
        return timer

    def destroy_node(self):
        if SIM.drop_publishes:       # main() 的 finally：模擬裡節點繼續活著
            return
        self._sim_dead = True


# ---- TF ----
class TransformException(Exception):
    pass


class LookupException(TransformException):
    pass


class ConnectivityException(TransformException):
    pass


class ExtrapolationException(TransformException):
    pass


class Buffer:
    def __init__(self, *_, **__):
        self._domain = None

    def lookup_transform(self, target_frame, source_frame, time, timeout=None):
        tf = self._domain.tf.get((target_frame, source_frame)) if self._domain else None
        if tf is None:
            raise LookupException(f'"{target_frame}" passed to lookupTransform argument target_frame does not exist')
        return tf

    def can_transform(self, target_frame, source_frame, time, timeout=None):
        return bool(self._domain and (target_frame, source_frame) in self._domain.tf)


class TransformListener:
    def __init__(self, buffer, node, **_):
        buffer._domain = node._sim_domain


class TransformBroadcaster:
    def __init__(self, node, **_):
        self.node = node

    def sendTransform(self, transforms):
        if not isinstance(transforms, (list, tuple)):
            transforms = [transforms]
        for t in transforms:
            self.node._sim_domain.tf[(t.header.frame_id, t.child_frame_id)] = copy.deepcopy(t)


StaticTransformBroadcaster = TransformBroadcaster


# ---- rclpy 進入點 ----
class _SpinCaptured(BaseException):
    """rclpy.spin() 在模擬裡不會真的轉：丟這個例外讓 main() 走完 finally，節點交給模擬引擎。"""


class ExternalShutdownException(Exception):
    pass


class SignalHandlerOptions:
    NO, SIGINT, SIGTERM, ALL = range(4)


def _rclpy_init(args=None, **_):
    pass


def _rclpy_spin(node, *_, **__):
    SIM.drop_publishes = True
    raise _SpinCaptured()


def _rclpy_shutdown(*_, **__):
    pass


# ====================================================================================
# launch 替身
# ====================================================================================
class LaunchContext:
    def __init__(self, configs):
        self.launch_configurations = configs


def _perform(value, context):
    if hasattr(value, 'perform'):
        return value.perform(context)
    if isinstance(value, (list, tuple)):
        return ''.join(str(_perform(v, context)) for v in value)
    return value


class LaunchConfiguration:
    def __init__(self, name, default=None):
        self.name, self.default = name, default

    def perform(self, context):
        if self.name in context.launch_configurations:
            return context.launch_configurations[self.name]
        if self.default is not None:
            return str(_perform(self.default, context))
        raise KeyError(f"launch 參數 '{self.name}' 沒有宣告")


class DeclareLaunchArgument:
    def __init__(self, name, *, default_value=None, description='', choices=None, **_):
        self.name, self.default_value, self.choices = name, default_value, choices


class OpaqueFunction:
    def __init__(self, *, function, args=None, kwargs=None):
        self.function, self.args, self.kwargs = function, args or [], kwargs or {}


class SetEnvironmentVariable:
    def __init__(self, name, value):
        self.name, self.value = name, value


class LaunchDescription:
    def __init__(self, entities=None):
        self.entities = list(entities or [])

    def add_action(self, action):
        self.entities.append(action)


class IfCondition:
    def __init__(self, predicate):
        self.predicate = predicate

    def evaluate(self, context):
        return str(_perform(self.predicate, context)).strip().lower() in ('true', '1')


class UnlessCondition(IfCondition):
    def evaluate(self, context):
        return not super().evaluate(context)


class ParameterValue:
    def __init__(self, value, *, value_type=None):
        self.value, self.value_type = value, value_type


class LaunchNode:
    def __init__(self, *, package, executable, name=None, namespace='', parameters=None, remappings=None,
                 condition=None, arguments=None, output=None, **_):
        self.package, self.executable, self.name, self.namespace = package, executable, name, namespace
        self.parameters, self.remappings, self.condition = parameters or [], remappings or [], condition
        self.arguments = arguments or []


def _yaml_typed(text):
    """launch_ros 對沒有指定型別的字串參數：照 YAML 規則猜型別。"""
    try:
        v = yaml.safe_load(text)
    except yaml.YAMLError:
        return text
    return v if isinstance(v, (bool, int, float, str)) else text


def _param_value(v, context):
    if isinstance(v, ParameterValue):
        raw = _perform(v.value, context)
        if v.value_type is None or not isinstance(raw, str):
            return _yaml_typed(raw) if isinstance(raw, str) else raw
        if v.value_type is bool:
            if raw.strip().lower() not in ('true', 'false'):
                raise ValueError(f'布林參數的值要是 true / false，給的是 {raw!r}')
            return raw.strip().lower() == 'true'
        if v.value_type is str:
            return raw
        typed = yaml.safe_load(raw)
        if v.value_type is float and isinstance(typed, int) and not isinstance(typed, bool):
            typed = float(typed)
        if not isinstance(typed, v.value_type):
            raise ValueError(f'參數值 {raw!r} 不是 {v.value_type.__name__}')
        return typed
    if hasattr(v, 'perform') or isinstance(v, (list, tuple)) and any(hasattr(x, 'perform') for x in v):
        return _yaml_typed(str(_perform(v, context)))
    return v


def _params_from_file(path, node_name, namespace):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    out = {}
    full = ('/' + namespace.strip('/') + '/' if namespace.strip('/') else '/') + node_name
    for key in ('/**', node_name, full):
        block = data.get(key) or {}
        out.update(block.get('ros__parameters') or {})
    return out


def evaluate_launch(car, launch_file, args=None):
    """執行一個 launch 檔，回傳要啟動的節點清單 [(package, executable, NodeSpec)]。"""
    with car:
        mod_name = f'_launch_{car.name}_{os.path.basename(launch_file).replace(".", "_")}'
        spec = importlib.util.spec_from_file_location(mod_name, launch_file)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        ld = mod.generate_launch_description()
        ctx = LaunchContext({k: str(v) for k, v in (args or {}).items()})
        declared = set()
        result = []

        def walk(entities):
            for e in entities:
                if isinstance(e, DeclareLaunchArgument):
                    declared.add(e.name)
                    if e.name not in ctx.launch_configurations:
                        if e.default_value is None:
                            raise ValueError(f'launch 參數 {e.name} 沒有預設值，必須指定')
                        ctx.launch_configurations[e.name] = str(_perform(e.default_value, ctx))
                    if e.choices and ctx.launch_configurations[e.name] not in e.choices:
                        raise ValueError(f'launch 參數 {e.name} 必須是 {e.choices}')
                elif isinstance(e, SetEnvironmentVariable):
                    os.environ[str(_perform(e.name, ctx))] = str(_perform(e.value, ctx))
                elif isinstance(e, OpaqueFunction):
                    walk(e.function(ctx, *e.args, **e.kwargs) or [])
                elif isinstance(e, LaunchDescription):
                    walk(e.entities)
                elif isinstance(e, LaunchNode):
                    if e.condition is not None and not e.condition.evaluate(ctx):
                        continue
                    name = _perform(e.name, ctx) if e.name else None
                    ns = str(_perform(e.namespace, ctx) or '')
                    params = {}
                    for block in e.parameters:
                        block = _perform(block, ctx) if hasattr(block, 'perform') else block
                        if isinstance(block, (str, os.PathLike)):
                            params.update(_params_from_file(str(block), name or e.executable, ns))
                        else:
                            for k, v in block.items():
                                params[str(_perform(k, ctx))] = _param_value(v, ctx)
                    remaps = {str(_perform(a, ctx)): str(_perform(b, ctx)) for a, b in e.remappings}
                    result.append((str(_perform(e.package, ctx)), str(_perform(e.executable, ctx)),
                                   NodeSpec(car.domain, name, ns, params, remaps, car)))
                elif e is None:
                    continue
                else:
                    raise TypeError(f'模擬不支援的 launch 動作：{type(e).__name__}')

        walk(ld.entities)
        unknown = set(args or {}) - declared
        if unknown:
            raise ValueError(f'{os.path.basename(launch_file)} 沒有這些 launch 參數：{sorted(unknown)}')
        return result


# ====================================================================================
# 一台車的程式碼（各自的工作區；兩台有同名但內容不同的套件，所以模組要分開）
# ====================================================================================
class CarCode:
    def __init__(self, name, src_root, domain, env=None):
        self.name, self.src_root, self.domain = name, os.path.abspath(src_root), domain
        self.env = env or {}
        self.modules = {}
        self.paths = [os.path.join(self.src_root, d) for d in sorted(os.listdir(self.src_root))
                      if os.path.isfile(os.path.join(self.src_root, d, d, '__init__.py'))]
        self.patches = {}           # 模組名 -> fn(module)：載入後、建立節點前要做的替換（序列埠、執行緒池）
        self.nodes = {}             # 名稱 -> 節點

    def owns(self, mod):
        f = getattr(mod, '__file__', None)
        return bool(f) and os.path.abspath(f).startswith(self.src_root + os.sep)

    # 兩台車有同名但內容不同的套件（car_control、car_v2v …），所以同一時間 sys.modules 裡只放一台的。
    def activate(self):
        global _ACTIVE
        if _ACTIVE is self:
            return
        if _ACTIVE is not None:
            _ACTIVE.deactivate()
        _ACTIVE = self
        self._saved_env = {k: os.environ.get(k) for k in self.env}
        os.environ.update(self.env)
        sys.modules.update(self.modules)
        sys.path[0:0] = self.paths
        self._n_modules = len(sys.modules)

    def deactivate(self):
        global _ACTIVE
        if _ACTIVE is not self:
            return
        _ACTIVE = None
        for p in self.paths:
            sys.path.remove(p)
        if len(sys.modules) != self._n_modules:          # 有新載入的模組：找出屬於這台車的
            for name, mod in list(sys.modules.items()):
                if name not in self.modules and (self.owns(mod) or name.startswith('_launch_' + self.name)):
                    self.modules[name] = mod
            importlib.invalidate_caches()
        for name in self.modules:
            sys.modules.pop(name, None)
        for k, v in self._saved_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v

    def __enter__(self):
        self.activate()
        return self

    def __exit__(self, *exc):
        return False

    def share_dir(self, package):
        return os.path.join(self.src_root, package)

    def entry_point(self, package, executable):
        setup_py = os.path.join(self.src_root, package, 'setup.py')
        with open(setup_py, encoding='utf-8') as f:
            m = re.search(r"['\"]%s\s*=\s*([\w.]+):(\w+)['\"]" % re.escape(executable), f.read())
        if not m:
            raise LookupError(f'{package} 的 setup.py 沒有 {executable} 這個 console_script'
                              f'（ros2 run / launch 會找不到執行檔）')
        return m.group(1), m.group(2)

    def module(self, name):
        with self:
            mod = importlib.import_module(name)
            self._apply_patches()
            return mod

    def _apply_patches(self):
        for name, mod in list(sys.modules.items()):
            if not self.owns(mod):
                continue
            if getattr(mod, '_sim_patched', False):
                continue
            mod._sim_patched = True
            for attr in ('monotonic',):                       # from time import monotonic
                if getattr(mod, attr, None) is _REAL_MONOTONIC:
                    setattr(mod, attr, SIM.monotonic)
            fn = self.patches.get(name)
            if fn:
                fn(mod)

    def spawn(self, package, executable, spec=None, **kw):
        """跟 ros2 run 一樣：找 console_script -> 呼叫 main()。回傳節點物件。"""
        spec = spec or NodeSpec(self.domain, car=self, **kw)
        module_name, func = self.entry_point(package, executable)
        with self:
            mod = importlib.import_module(module_name)
            self._apply_patches()
            SIM.pending_spec, SIM.drop_publishes = spec, False
            SIM.cur_domain = self.domain
            try:
                getattr(mod, func)()
            except _SpinCaptured:
                pass
            finally:
                SIM.drop_publishes, SIM.pending_spec, SIM.cur_domain = False, None, None
            self._apply_patches()
        node = getattr(spec, 'node', None)
        if node is None:
            raise RuntimeError(f'{package}/{executable} 的 main() 沒有建立節點就結束了')
        self.nodes[node.get_name()] = node
        return node

    def launch(self, package, launch_name, args=None):
        """跟 ros2 launch 一樣：執行 launch 檔，把裡面的節點全部建起來。"""
        path = os.path.join(self.src_root, package, 'launch', launch_name)
        return [self.spawn(pkg, exe, spec) for pkg, exe, spec in evaluate_launch(self, path, args)]




def _get_package_share_directory(package):
    if _ACTIVE is not None and os.path.isdir(_ACTIVE.share_dir(package)):
        return _ACTIVE.share_dir(package)
    raise LookupError(f"package '{package}' not found（模擬：目前的工作區裡沒有這個套件）")


def make_car(name, src_root, domain, env=None):
    car = CarCode(name, src_root, domain, env)
    _CURRENT_CARS.append(car)
    return car


# ====================================================================================
# 安裝替身模組
# ====================================================================================
def install(extra_msg_dirs=()):
    for pkg, name, spec in _STD_MSGS:
        register_msg(pkg, name, spec)
    for pkg, path in extra_msg_dirs:
        register_msg_dir(pkg, path)

    rclpy = _module('rclpy')
    rclpy.init, rclpy.shutdown, rclpy.spin = _rclpy_init, _rclpy_shutdown, _rclpy_spin
    rclpy.spin_once = _rclpy_spin
    rclpy.ok = lambda *a, **k: True
    _module('rclpy.node').Node = Node
    t = _module('rclpy.time')
    t.Time = Time
    d = _module('rclpy.duration')
    d.Duration = Duration
    _module('rclpy.executors').ExternalShutdownException = ExternalShutdownException
    _module('rclpy.signals').SignalHandlerOptions = SignalHandlerOptions
    q = _module('rclpy.qos')
    q.QoSProfile, q.ReliabilityPolicy, q.DurabilityPolicy = QoSProfile, ReliabilityPolicy, DurabilityPolicy
    q.qos_profile_sensor_data = qos_profile_sensor_data
    q.HistoryPolicy = types.SimpleNamespace(KEEP_LAST='keep_last', KEEP_ALL='keep_all')

    tf2 = _module('tf2_ros')
    for cls in (Buffer, TransformListener, TransformBroadcaster, TransformException, LookupException,
                ConnectivityException, ExtrapolationException):
        setattr(tf2, cls.__name__, cls)
    tf2.StaticTransformBroadcaster = StaticTransformBroadcaster

    launch = _module('launch')
    launch.LaunchDescription = LaunchDescription
    a = _module('launch.actions')
    a.DeclareLaunchArgument, a.OpaqueFunction = DeclareLaunchArgument, OpaqueFunction
    a.SetEnvironmentVariable = SetEnvironmentVariable
    _module('launch.substitutions').LaunchConfiguration = LaunchConfiguration
    c = _module('launch.conditions')
    c.IfCondition, c.UnlessCondition = IfCondition, UnlessCondition
    _module('launch_ros.actions').Node = LaunchNode
    _module('launch_ros.parameter_descriptions').ParameterValue = ParameterValue
    _module('ament_index_python.packages').get_package_share_directory = _get_package_share_directory

    # pyserial：car_v2v.serial_link 會 import；真正的連線在模擬裡被換成 SimSerialLink
    serial = _module('serial')
    serial.SerialException = type('SerialException', (OSError,), {})
    serial.Serial = type('Serial', (), {'__init__': lambda self, *a, **k: (_ for _ in ()).throw(
        serial.SerialException('模擬裡沒有序列埠'))})

    _time.monotonic = SIM.monotonic       # 節點用 time.monotonic() 計時：換成模擬時間
