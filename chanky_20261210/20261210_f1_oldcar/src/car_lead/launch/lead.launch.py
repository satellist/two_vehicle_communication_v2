"""前車自走（沿中心線）+ 雙車協調。

    ros2 launch car_lead lead.launch.py centerline_csv:=/path/to/xxx_centerline.csv \
        speed_to_erpm_gain:=4614.0 [cruise_speed:=0.5] [max_speed:=0.6] [peer_lost_mode:=stop] …

會啟動三個節點：
    lead_bridge       /drive -> VESC（原本的 drive_to_vesc_bridge + 看門狗）；start_bridge:=false 可以不開
    pure_pursuit      car_control 原本的 Pure Pursuit（沒有改），輸出 remap 到 /lead/drive
    lead_supervisor   啟用開關、安全檢查、速度策略 -> /drive

前提：感測器、定位（TF map->base_link）已經在跑；雙車測試時 car_v2v 也要在跑。
預設不會控制車子：lead_supervisor 要持續收到 /lead/enable = True（GUI 的「啟用」開關）。
不用 GUI 時：ros2 topic pub -r 5 /lead/enable std_msgs/msg/Bool "{data: true}"（Ctrl+C 就停）。
"""
import glob
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# (名稱, 預設值, 型別, 說明)
ARGS = [
    ('centerline_csv', '', str, '中心線 CSV（跟 car_v2v 用同一條；兩台車要一樣）'),
    ('waypoint_csv', 'auto', str,
     'Pure Pursuit 實際追的路線 CSV。auto = 中心線旁邊有 <地圖>_centerline_overtake.csv（後車超車地圖匯出的前車固定路線，'
     '隨地圖包傳過來）就用它，沒有就用 centerline_csv；center = 一律用 centerline_csv'),
    ('start_bridge', 'true', str, '啟動 lead_bridge；已經有別的 drive_to_vesc_bridge 在跑時填 false'),
    # 速度
    ('cruise_speed', '0.3', float, '巡航速度 m/s。前車不讓路，後車要在可並排的路段裡超完：前車最多可以多快依當天的地圖和後車的 max_speed 而定，'
                                   '看後車啟動超車程式時 log 印的建議（或筆電上 sim/mapcheck.py）。map_20261210_1737 + 後車 1.4：0.40 以下'),
    ('max_speed', '0.6', float, '速度硬上限 m/s'),
    ('accel', '0.3', float, '加速度上限 m/s²'),
    ('decel', '0.5', float, '減速度上限 m/s²'),
    # Pure Pursuit
    ('lookahead', '0.5', float, 'Pure Pursuit 前視距離 m'),
    ('wheelbase', '0.33', float, '軸距 m'),
    ('max_steering', '0.42', float, '最大轉角 rad（Pure Pursuit 和橋接用同一個值）'),
    # 雙車
    ('peer_lost_mode', 'stop', str, '對方離線 / 地圖不一致時：stop 平順停車、slow 降速、ignore 不管（單車測試）'),
    ('peer_lost_speed', '0.3', float, 'peer_lost_mode=slow 時的速度 m/s'),
    ('peer_recover_s', '1.0', float, '通訊恢復後連續正常多久才回到巡航'),
    ('yield_enable', 'false', bool, '對方超車中時降速。預設關閉：前車不讓路，等速繞圈，由後車自己超'),
    ('yield_on_request', 'false', bool, '對方跟車 / 準備超車時也降速'),
    ('yield_factor', '0.7', float, '降速到巡航速度的幾成'),
    ('yield_min_speed', '0.25', float, '降速下限 m/s'),
    ('yield_gap_behind', '2.5', float, '對方在後方幾公尺內才降速'),
    ('yield_gap_ahead', '1.0', float, '對方超到前方幾公尺內仍維持降速'),
    ('yield_hold_s', '2.0', float, '條件消失後再維持降速幾秒'),
    # 安全
    ('pose_max_age', '0.3', float, '定位超過幾秒沒更新就停車'),
    ('max_offtrack', '0.5', float, '離中心線超過幾公尺就停車；0 = 不檢查'),
    ('heading_max_deg', '100.0', float, '車頭跟中心線方向差超過幾度就停車；0 = 不檢查'),
    ('pose_jump_m', '0.3', float, '定位一次跳超過幾公尺就當成定位跳動，停車 2 秒；0 = 不檢查'),
    ('pose_stuck_s', '0.5', float, '馬達在轉但定位位置不變超過幾秒就停車；0 = 不檢查'),
    ('front_stop_dist', '0.45', float, '雷達正前方幾公尺內有障礙就停車（從雷達算起；車頭在雷達前方約 0.32 m，所以要比它大）；0 = 不用雷達防撞'),
    ('front_half_angle_deg', '12.0', float, '正前方的範圍 ±度（front_corridor:=false 或沒有路線時才用）'),
    ('front_corridor', 'true', bool,
     '雷達防撞看「沿路線的走廊」（前車接下來要掃過的範圍：車身 + corridor_margin）；並排的車、彎道的牆不在走廊內不會停。'
     'false = 回到舊的正前方扇形。停車距離 = front_stop_dist（從雷達沿路線量）+ 速度 × corridor_react_s'),
    ('corridor_margin', '0.08', float, '走廊：車身外的邊界餘裕 m（要小於並排時兩車車身間距、路線離牆的距離，再扣定位抖動約 0.03）'),
    ('corridor_hold_extra', '0.04', float, '走廊：因為障礙停下來之後，障礙離走廊 margin + 這麼多以內都算還在（不會一路蹭過去）'),
    ('corridor_react_s', '0.3', float, '走廊：停車距離再加 速度 × 這麼多秒（雷達週期 + 確認 + 煞車）'),
    ('corridor_min_points', '3', int, '走廊：至少幾個雷達點才算有障礙（濾掉單一雜點）'),
    ('corridor_confirm_scans', '2', int, '走廊：連續幾筆雷達都在停車距離內才停'),
    ('laser_to_front', '0.32', float, '雷達到車頭 m（實車量）'),
    ('laser_to_rear', '0.20', float, '雷達到車尾 m（實車量）'),
    ('body_width', '0.27', float, '車寬 m（實車量）'),
    ('laser_x', '0.11', float, 'base_link 到雷達（往前）m；有 TF base_link->雷達 時用 TF'),
    ('reverse_guard', 'true', bool, '指令往前但車子倒退時停車並鎖住'),
    # 底盤（預設 = car_control/drive_to_vesc_bridge.py 原本寫死的值，除了換算值）
    ('speed_to_erpm_gain', '4614.0', float, '車速 -> ERPM；跟 car_v2v 用同一個值（含正負號）'),
    ('max_erpm', '6000.0', float, 'ERPM 上限'),
    ('servo_left', '0.15', float, '舵機最左'),
    ('servo_center', '0.50', float, '舵機中位'),
    ('servo_right', '0.85', float, '舵機最右'),
    ('invert_steering', 'false', bool, '左右相反時填 true'),
    ('drive_timeout', '0.25', float, '橋接看門狗：/drive 多久沒指令就停車'),
]
TYPE = {name: typ for name, _, typ, _ in ARGS}


def val(name):
    return ParameterValue(LaunchConfiguration(name), value_type=TYPE[name])


def params(*names):
    return {n: val(n) for n in names}


OVERTAKE_SUFFIX = '_overtake.csv'      # <地圖>_centerline.csv -> <地圖>_centerline_overtake.csv


def overtake_route(centerline_csv):
    """後車匯出的前車固定路線：<中心線>_overtake.csv。
    沒有的話，同一張地圖只有「一條」別的 …_centerline*_overtake.csv（後車的超車資產是另一個方向）就用那一條。"""
    if not centerline_csv.endswith('.csv'):
        return None
    base = centerline_csv[:-len('.csv')]
    if os.path.isfile(base + OVERTAKE_SUFFIX):
        return base + OVERTAKE_SUFFIX
    stem = base.rsplit('_centerline', 1)[0]
    others = sorted(glob.glob(glob.escape(stem) + '_centerline*' + OVERTAKE_SUFFIX))
    return others[0] if len(others) == 1 else None


def pick_waypoints(waypoint_csv, centerline_csv):
    """Pure Pursuit 要追哪一條線（說明見 ARGS 的 waypoint_csv）。"""
    choice = waypoint_csv.strip()
    if choice in ('', 'center'):
        return centerline_csv
    if choice != 'auto':
        return os.path.expanduser(choice)
    return overtake_route(centerline_csv) or centerline_csv


def drive_nodes(context):
    centerline = LaunchConfiguration('centerline_csv').perform(context)
    path = pick_waypoints(LaunchConfiguration('waypoint_csv').perform(context), centerline)
    same = os.path.abspath(path) == os.path.abspath(centerline) if path and centerline else True
    print(f'[car_lead] Pure Pursuit 路線：{path}' + ('' if same else '（後車超車地圖匯出的路線）'), flush=True)
    if same and LaunchConfiguration('waypoint_csv').perform(context).strip() == 'auto' and centerline.endswith('.csv'):
        print(f'[car_lead] ⚠ 沒有 {os.path.basename(centerline[:-len(".csv")] + OVERTAKE_SUFFIX)}（後車匯出的前車固定路線）：'
              f'前車走中心線，後車會判定前車不在它的路線上（lead_off_line）、只跟車不超車。'
              f'先在後車啟動超車程式，再用「傳地圖」送過來', flush=True)
    pursuit = Node(
        package='car_control', executable='pure_pursuit_tf', name='pure_pursuit', output='screen',
        # 原本的 Pure Pursuit 用固定速度；這裡給它上限值，實際速度由 lead_supervisor 決定
        parameters=[{'waypoint_csv': path, 'speed': val('max_speed'),
                     **params('lookahead', 'wheelbase', 'max_steering')}],
        remappings=[('/ackermann_cmd', '/lead/drive')])
    supervisor = Node(
        package='car_lead', executable='lead_supervisor', name='lead_supervisor', output='screen',
        # 偏離 / 車頭方向要對照「實際在追的那條線」檢查（賽道進度仍由 car_v2v 用共同的 centerline_csv 算）
        parameters=[{'centerline_csv': path, **params(
            'cruise_speed', 'max_speed', 'accel', 'decel', 'peer_lost_mode',
            'peer_lost_speed', 'peer_recover_s', 'yield_enable', 'yield_on_request', 'yield_factor',
            'yield_min_speed', 'yield_gap_behind', 'yield_gap_ahead', 'yield_hold_s', 'pose_max_age',
            'max_offtrack', 'heading_max_deg', 'pose_jump_m', 'pose_stuck_s', 'front_stop_dist', 'front_half_angle_deg', 'reverse_guard',
            'front_corridor', 'corridor_margin', 'corridor_hold_extra', 'corridor_react_s', 'corridor_min_points', 'corridor_confirm_scans',
            'laser_to_front', 'laser_to_rear', 'body_width', 'laser_x',
            'speed_to_erpm_gain')}])
    return [pursuit, supervisor]


def generate_launch_description():
    decl = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
    bridge = Node(
        package='car_lead', executable='lead_bridge', name='drive_to_vesc_bridge', output='screen',
        condition=IfCondition(LaunchConfiguration('start_bridge')),
        parameters=[params('servo_left', 'servo_center', 'servo_right', 'max_steering', 'invert_steering',
                           'speed_to_erpm_gain', 'max_erpm', 'drive_timeout')])
    return LaunchDescription(decl + [bridge, OpaqueFunction(function=drive_nodes)])
