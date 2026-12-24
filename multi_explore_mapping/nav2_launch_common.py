"""
Nav2 multi-robot launch helpers
================================
任意台数のロボットに対して、同じNav2ノード構成・同じ共有パラメータyaml
(config/nav2_shared_params.yaml)を使って起動するための共通コード。

以前はロボットごとに nav2_robot1_params.yaml / nav2_robot2_params.yaml という
ほぼ同一の中身のyamlファイルを用意し、6つのlaunchファイルがそれぞれ
make_nav2_nodes() を重複定義していた。台数を固定2台から可変N台にするにあたり、
この重複を解消する:
  - パラメータは「全ロボット共通のyaml(/**:ワイルドカード)」+
    「ロボットごとの小さな上書きyaml(robot_base_frame 等、本当に異なる値だけ)」
    の2層に分離した。
  - make_nav2_nodes() はここに1つだけ定義し、全launchファイルから import する。

ロボット台数そのものを増やすときに本質的な壁になるのは地図統合(ICP)の
ハブ&スポーク方式への変更であり、こちらは icp_map_matching_node.cpp 側で対応済み。
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction
from launch_ros.actions import Node

TF_REMAP = [('tf', '/tf'), ('tf_static', '/tf_static')]

# 起動ごとの一意なスポーン位置。既存の2台運用との互換のため、先頭2件は
# これまでの (3, 0) / (-3, 0) 相当の値をそのまま残してある
# (simulation_world.launch.py の DEFAULT_ROBOT_POSES と同じ値)。
# 3台目以降は、既存の密集クラスタと衝突しないよう外側に広げる格子状配置を
# 自動生成する(_extra_pose参照)。
_PRESET_POSES = [
    (1.0, 0.0, 0.0),
    (0.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (-2.0, 0.0, 0.0),
    (0.0, -2.0, 0.0),
    (-2.0, -2.0, 0.0),
]


def _extra_pose(index: int) -> tuple:
    """_PRESET_POSES を使い切った分(index >= len(_PRESET_POSES))のスポーン
    位置を機械的に生成する。原点を中心に3m間隔の格子を外側から埋める。
    """
    n = index - len(_PRESET_POSES)
    ring = 0
    count = 0
    side = 1
    # 3x3, 5x5, ... と環状にリングを広げて埋める (中心からの距離で一意)
    while True:
        ring += 1
        side = ring * 2 + 1
        ring_cells = side * side - (side - 2) * (side - 2)
        if n < count + ring_cells:
            offset = n - count
            # リング上を単純に左上から時計回りに並べる
            top = side
            perimeter = []
            for x in range(-ring, ring + 1):
                perimeter.append((x, -ring))
            for y in range(-ring + 1, ring + 1):
                perimeter.append((ring, y))
            for x in range(ring - 1, -ring - 1, -1):
                perimeter.append((x, ring))
            for y in range(ring - 1, -ring, -1):
                perimeter.append((-ring, y))
            gx, gy = perimeter[offset % len(perimeter)]
            return (float(gx) * 3.0, float(gy) * 3.0, 0.0)
        count += ring_cells


def robot_names(num_robots: int) -> list:
    """['robot_1', 'robot_2', ...] を num_robots 台分返す。"""
    return [f'robot_{i + 1}' for i in range(num_robots)]


def default_robot_pose(index: int) -> tuple:
    """0始まりのindexに対応するデフォルトスポーン位置 (x, y, yaw) を返す。"""
    if index < len(_PRESET_POSES):
        return _PRESET_POSES[index]
    return _extra_pose(index)


def default_robot_poses(num_robots: int) -> list:
    return [default_robot_pose(i) for i in range(num_robots)]


def write_robot_overrides_yaml(robot_name: str, map_mode: str = 'merged') -> str:
    """ロボットごとに本当に異なる値だけを書いた小さなyamlを一時ファイルに
    書き出し、そのパスを返す。

    map_mode:
      'merged' (既定) -> global_costmapのstatic_layerは統合地図 /map を使う
      'own'           -> 自分のロボット個別SLAM地図 /<robot_name>/map を使う
    """
    map_topic = '/map' if map_mode != 'own' else f'/{robot_name}/map'
    scan_topic = f'/{robot_name}/scan'

    # obstacle_layer.scan.topic は相対名("scan")のままだと Costmap2DROS 自身の
    # 内部名前空間("<robot>/local_costmap"等)を基準に解決されてしまい、
    # 実際にスキャンが配信されている "/<robot>/scan" には届かない
    # (旧 nav2_robotN_params.yaml でも絶対パスで書かれていた箇所)。
    # そのためここでロボットごとに絶対トピック名で明示的に上書きする。
    content = f"""\
/**:
  ros__parameters:
    robot_base_frame: "{robot_name}/base_footprint"

{robot_name}/local_costmap/local_costmap:
  ros__parameters:
    global_frame: "{robot_name}/odom"
    rolling_window: true
    width: 3
    height: 3
    obstacle_layer:
      scan:
        topic: "{scan_topic}"

{robot_name}/behavior_server:
  ros__parameters:
    global_frame: "{robot_name}/odom"

{robot_name}/global_costmap/global_costmap:
  ros__parameters:
    plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
    static_layer:
      plugin: "nav2_costmap_2d::StaticLayer"
      map_subscribe_transient_local: True
      map_topic: "{map_topic}"
    obstacle_layer:
      scan:
        topic: "{scan_topic}"
"""
    tmp = tempfile.NamedTemporaryFile(
        mode='w', suffix=f'_{robot_name}_nav2_overrides.yaml', delete=False)
    tmp.write(content)
    tmp.close()
    return tmp.name


def make_nav2_nodes(robot_name: str, shared_params_file: str, map_mode: str = 'merged') -> list:
    """robot_name 名前空間用の Nav2 ノード群を生成する。

    shared_params_file: config/nav2_shared_params.yaml のパス
      (全ロボット共通、/**:ワイルドカード)。
    map_mode: write_robot_overrides_yaml() 参照。
    """
    pkg_dir = get_package_share_directory('multi_explore_mapping')
    bt_xml_path = os.path.join(pkg_dir, 'config', 'nav2_bt_fast_fail.xml')
    overrides_file = write_robot_overrides_yaml(robot_name, map_mode)
    params = [shared_params_file, overrides_file]

    return [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            namespace=robot_name,
            output='screen',
            parameters=params,
            remappings=TF_REMAP,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            namespace=robot_name,
            output='screen',
            parameters=params,
            remappings=TF_REMAP,
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            namespace=robot_name,
            output='screen',
            parameters=[*params, {'default_nav_to_pose_bt_xml': bt_xml_path}],
            remappings=TF_REMAP,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            namespace=robot_name,
            output='screen',
            parameters=params,
            remappings=TF_REMAP,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            namespace=robot_name,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'bt_navigator',
                    'behavior_server',
                    # costmap は controller_server / planner_server が内部で起動するので
                    # ここに書かない(書くと二重に遷移させて bringup が中断される)。
                ],
            }],
        ),
    ]


def make_all_nav2_nodes(robots: list, shared_params_file: str, map_mode: str = 'merged',
                         stagger_sec: float = 10.0) -> list:
    """robots (ロボット名のリスト) 全員分のNav2ノードをまとめて生成する。
    1台目は即起動、2台目以降は stagger_sec ずつ遅延起動する
    (bt_navigatorの初期化が同時起動だと競合するため)。
    """
    actions = []
    for i, robot in enumerate(robots):
        nodes = make_nav2_nodes(robot, shared_params_file, map_mode)
        if i == 0:
            actions.extend(nodes)
        else:
            actions.append(TimerAction(period=stagger_sec * i, actions=nodes))
    return actions
