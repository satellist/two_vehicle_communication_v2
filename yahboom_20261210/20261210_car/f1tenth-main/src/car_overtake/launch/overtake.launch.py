"""超車整套啟動：overtaking_ros2（地圖資產、決策）+ car_control（局部路徑 Pure Pursuit）
+ car_overtake（加速版 path_generation、自動恢復版 relative_state、輸入轉接 overtake_inputs、
  安全仲裁 overtake_supervisor）。

    ros2 launch car_overtake overtake.launch.py map_id:=map_20261105_1722 [bundle_id:=v1] [max_speed:=1.4]

maps_root 預設是 <工作區上一層>/map/overtake_maps（build_overtake_map 的輸出位置）；
manifest_sha256 沒給就讀 <maps_root>/<map_id>/<bundle_id>.sha256；map_id 沒給就用最新建的那一份。

前提（由車上原本的流程負責）：定位（TF map->base_link）、VESC（/odom、drive_to_vesc_bridge）、
雙車通訊 car_v2v（/v2v/opponent、/v2v/peer_alive）。

預設不會控制車子：supervisor 要持續收到 /overtake/enable=True 才會輸出 /drive（GUI 的「啟用」開關）。
"""
import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


SIZE_ARGS = ('ego_length', 'ego_width', 'lead_length', 'lead_width')


def default_maps_root():
    ws = os.environ.get('CAR_WS') or os.path.abspath(os.path.join(
        get_package_share_directory('car_overtake'), '..', '..', '..', '..'))
    return os.path.join(os.path.dirname(ws), 'map', 'overtake_maps')


def setup(context):
    val = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    root = Path(val('maps_root')).expanduser()
    map_id, bundle_id = val('map_id'), val('bundle_id')
    if not map_id:
        bundles = sorted(root.glob('*/v*/bundle.json'), key=lambda p: p.stat().st_mtime)
        if not bundles:
            raise RuntimeError(f'{root} 裡沒有地圖資產，先執行 ros2 run car_overtake build_overtake_map')
        map_id, bundle_id = bundles[-1].parent.parent.name, bundles[-1].parent.name
    bundle = root / map_id / bundle_id
    sha = val('manifest_sha256')
    if not sha:
        sha_file = root / map_id / f'{bundle_id}.sha256'
        if not sha_file.exists():
            raise RuntimeError(f'找不到 {sha_file}，請用 manifest_sha256:= 指定')
        sha = sha_file.read_text().split()[0]
    from overtaking_ros2.map_assets import verify_bundle
    manifest = verify_bundle(root, map_id, bundle_id, sha)      # 跟原版 launch 一樣先驗證整包資產
    config = json.loads((bundle / manifest['planning_report']).read_text())
    ot_share = get_package_share_directory('overtaking_ros2')
    model_file = os.path.join(ot_share, 'config', 'vehicle_model.yaml')
    import yaml
    model = yaml.safe_load(Path(model_file).read_text())
    common = dict(maps_root=str(root), manifest_sha256=sha)

    def node(name, params, package='overtaking_ros2', executable=None):
        return Node(package=package, executable=executable or name, name=name, namespace='overtaking',
                    parameters=[params], output='screen')

    strategy = val('strategy')
    if strategy not in ('lane', 'stock'):
        raise RuntimeError('strategy 必須是 lane 或 stock')
    # 車道版超車時可以比巡航快（pass_speed）。Pure Pursuit 的 speed 參數在 target_path 模式是「路徑速度的上限」，
    # 要跟著放寬，否則比巡航快的路徑會被整條拒絕、車子停住
    # max_speed 是安全仲裁的硬上限：pass_speed 比它高也沒用（決策以為能開那麼快、實際被限速，
    # 預演就不準了，會超到一半才發現來不及），所以超車最高速不超過 max_speed
    max_speed = float(val('max_speed'))
    top_speed = min(float(val('pass_speed')) or max_speed, max_speed) if strategy == 'lane' else 0.0
    if strategy == 'lane' and float(val('pass_speed')) > max_speed:
        print(f'[car_overtake] pass_speed {float(val("pass_speed")):.2f} 超過 max_speed {max_speed:.2f}：'
              f'超車最高速改用 {max_speed:.2f} m/s（要更快請把 max_speed 一起調高）', flush=True)
    decision = dict(common, model_file=model_file, ego_body_frame='base_link',
                    max_plan_age=float(val('max_plan_age')), pair_clearance=float(val('pair_clearance')),
                    **{k: float(val(k)) for k in SIZE_ARGS})
    if strategy == 'lane':
        # 車道版策略（car_overtake/strategy.py）：不需要 path_generation
        decision.update(cruise_speed=float(val('cruise_speed')), follow_gap=float(val('follow_gap')),
                        return_gap=float(val('return_gap')), lead_bay=float(val('lead_bay')),
                        pass_speed=top_speed, ego_jump_hold_s=float(val('ego_jump_hold_s')),
                        ego_center_offset=float(val('ego_center_offset')),
                        steer_model=val('steer_model'), servo_span=float(val('servo_span')),
                        ego_brake=float(val('ego_brake')))
    stack = [
        node('map_assets', dict(common, map_id=map_id, bundle_id=bundle_id)),
        node('overtaking_decision', decision, package='car_overtake',
             executable='overtake_decision' if strategy == 'lane' else 'overtake_decision_stock'),
        node('pure_pursuit', dict(
            path_source='target_path', base_frame='base_link', geometry_id=manifest['geometry_id'],
            control_period=.05, target_max_age=float(val('max_plan_age')), pose_max_age=.15,
            lookahead=config['pp_lookahead_m'], speed=max(config['speed_mps'], top_speed),
            wheelbase=model['lf'] + model['lr'], max_steering=min(-model['s_min'], model['s_max'])),
            package='car_control', executable='pure_pursuit_tf'),
    ]
    if strategy == 'stock':
        # 原版：五條候選路徑（加速版 path_generation）+ OvertakingSelector
        stack.append(node('path_generation', dict(common, model_file=model_file),
                          package='car_overtake', executable='overtake_path_generation'))
    relative = node('relative_state', dict(
        geometry_id=manifest['geometry_id'], geometry_dir=str(bundle / 'geometry'),
        map_yaml=str(bundle / manifest['map_yaml']), ego_body_frame='base_link',
        opponent_body_frame='opponent/base_link', ego_odom='/overtaking/input/ego_odom',
        opponent_odom='/overtaking/input/opponent_odom', steering_topic='/overtaking/input/steering',
        max_speed_mps=3.0), package='car_overtake', executable='overtake_relative_state')
    inputs = Node(package='car_overtake', executable='overtake_inputs', name='overtake_inputs',
                  output='screen', parameters=[{'imu_topic': val('imu_topic'),
                              'ego_center_offset': float(val('ego_center_offset')),
                              'opponent_center_offset': float(val('opponent_center_offset')),
                              'opponent_max_age': float(val('opponent_max_age'))}])
    supervisor = Node(package='car_overtake', executable='overtake_supervisor', name='overtake_supervisor',
                      output='screen', parameters=[{
                          'max_speed': max_speed,
                          'require_peer': val('require_peer').lower() == 'true'}])
    print(f'[car_overtake] 地圖資產 {bundle}（SHA {sha[:12]}…）', flush=True)
    # 匯出前車的固定路線 <地圖>_centerline_overtake.csv：用 GUI「傳地圖」送到前車後，前車就會照這條線走
    try:
        from car_overtake.refline import export_for_map
        out = export_for_map(root, map_id, bundle_id, float(val('pair_clearance')), float(val('lead_bay')),
                             {k: float(val(k)) for k in SIZE_ARGS})
        print(f'[car_overtake] 前車用的路線：{out[0]}（{out[1]}）' if out else
              '[car_overtake] 找不到對應的 .pbstream，沒有匯出前車用的路線（可用 export_overtake_refline 手動匯出）',
              flush=True)
    except Exception as exc:        # 匯出路線只是附帶的：任何錯誤都不能讓整個超車 launch 起不來
        print(f'[car_overtake] 匯出前車用的參考線失敗：{exc}', flush=True)
    return stack + [relative, inputs, supervisor]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maps_root', default_value=default_maps_root()),
        DeclareLaunchArgument('map_id', default_value='', description='空 = 最新建的地圖資產'),
        DeclareLaunchArgument('bundle_id', default_value='v1'),
        DeclareLaunchArgument('manifest_sha256', default_value='', description='空 = 讀 <bundle_id>.sha256'),
        DeclareLaunchArgument('max_speed', default_value='1.4',
                              description='安全仲裁的速度上限 m/s，也是超車時最高可以開多快（巡航仍然是地圖資產的速度）。'
                                          '要多快才超得過前車依地圖而定：啟動時 log 會印「前車 X m/s → 後車要 Y m/s」的表和建議'
                                          '（map_20261210_1737_cw_smooth：前車 0.25 ~ 0.40 要 1.4；1.0 只超得過 0.2）'),
        DeclareLaunchArgument('pass_speed', default_value='0',
                              description='車道版：超車時最高可以開多快 m/s（0 = 跟 max_speed 一樣）。'
                                          '巡航仍然是地圖資產的速度；超車實際用多快由策略依前車車速決定'),
        DeclareLaunchArgument('imu_topic', default_value='',
                              description='偏航角速度改用 IMU（例如 /sensors/imu/raw）；空 = 用 /odom'),
        DeclareLaunchArgument('require_peer', default_value='true', description='雙車通訊斷線就停車'),
        DeclareLaunchArgument('pair_clearance', default_value='0.12',
                              description='兩車車身之間保留的距離 m（原版 0.05）；還會擦撞就加大，都不超車就減小'),
        *[DeclareLaunchArgument(k, default_value='0.0', description='車身尺寸 m；0 = 用地圖資產的值（長 0.51、寬 0.27）')
          for k in SIZE_ARGS],
        DeclareLaunchArgument('steer_model', default_value='servo',
                              description='預測用的轉向模型。servo = 照舵機中位（calibration/servo_trim.yaml）和端點算左右各自轉得到幾度'
                                          '（中位 0.55 時右轉只有 0.36 rad）；ideal = 左右都轉得到 0.42 rad（舊的行為）'),
        DeclareLaunchArgument('servo_span', default_value='0.35',
                              description='舵機值離中位多少 = 前輪轉 0.42 rad。實車量過迴轉半徑後再改（見部署說明「上車前要量的」）'),
        DeclareLaunchArgument('ego_brake', default_value='3.5',
                              description='預測用的煞車減速度 m/s²。實車量過煞停距離後再改（量到的比 3.5 小就要調低）'),
        DeclareLaunchArgument('ego_jump_hold_s', default_value='2.0',
                              description='後車自己的定位跳動後，先停幾秒再恢復'),
        DeclareLaunchArgument('opponent_max_age', default_value='0.15',
                              description='前車的資料最多可以多舊（秒，含通訊延遲）；更舊就當成沒有前車資料而停車。'
                                          '30 Hz 下 0.15 容許連掉 2 包'),
        DeclareLaunchArgument('ego_center_offset', default_value='0.17',
                              description='本車 base_link（後輪軸）到車身中心 m'),
        DeclareLaunchArgument('opponent_center_offset', default_value='0.17',
                              description='對方送來的位置到它車身中心 m（量過對方的車再填）'),
        DeclareLaunchArgument('strategy', default_value='lane',
                              description='lane = 車道版策略（前車照固定路線等速走、不讓路；後車在夠寬的路段從外側超過去）；stock = 原版五條候選路徑'),
        DeclareLaunchArgument('cruise_speed', default_value='0.0',
                              description='車道版：巡航（前面沒車時）的速度 m/s；0 = 用地圖資產的 speed_mps。超車速度由決策自己選，最高到 max_speed'),
        DeclareLaunchArgument('lead_bay', default_value='0.25', description='前車的固定路線在寬的路段往內側靠多少 m，把外側留給後車超車（0 = 純參考線）'),
        DeclareLaunchArgument('follow_gap', default_value='1.2', description='車道版：跟車距離 m（兩車中心）'),
        DeclareLaunchArgument('return_gap', default_value='0.9', description='車道版：超到前方多遠才回中心線 m'),
        DeclareLaunchArgument('max_plan_age', default_value='0.35',
                              description='決策路徑有效期（秒）；原版 0.25，見 decision_node.py'),
        # numba JIT 快取放在可寫、會保留的位置：第二次啟動起不用重新編譯（首次約 7 秒）
        SetEnvironmentVariable('NUMBA_CACHE_DIR', os.path.expanduser('~/.cache/numba_overtake')),
        OpaqueFunction(function=setup),
    ])
