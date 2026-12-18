from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from multi_explore_mapping.nav2_launch_common import robot_names, default_robot_poses


def launch_setup(context, *args, **kwargs):
    num_robots = int(LaunchConfiguration('num_robots').perform(context))

    names = robot_names(num_robots)
    # simulation_world.launch.py と同じスポーン位置生成ロジックを使う。
    # ICPの初期位置はこのスポーン座標と一致させる必要がある。
    poses = default_robot_poses(num_robots)
    init_x   = [p[0] for p in poses]
    init_y   = [p[1] for p in poses]
    init_yaw = [p[2] for p in poses]

    icp_matching_node = Node(
        package='multi_explore_mapping',
        executable='icp_map_matching_node',
        name='icp_matching',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_names': names,
            'init_x':       init_x,
            'init_y':       init_y,
            'init_yaw':     init_yaw,
            # ICP パラメータ
            'max_icp_iterations':        50,
            'icp_convergence_threshold': 0.05,  # メートル単位
            'max_feature_points':        2000,
            # 特徴点の空間均一化 (ボクセルグリッドフィルタ)
            # 壁密集部への偏りを防ぎ ICP 精度を改善。0.1〜0.25m が目安。
            'voxel_size':                0.15,
            # 性能パラメータ: マージ書き込み用縮小倍率と統合周期
            # ※特徴点抽出は元解像度で行うためこの値は ICP 精度に影響しない
            'map_downsample_factor':     1,    # 解像度を2倍粗くして書き込みコストを1/4に
            'target_period_sec':         2.0,  # 処理が長引いても詰まらないよう自己再スケジュール
        }]
    )

    # SLAM が安定してからマッチングを開始
    delayed_icp = TimerAction(period=10.0, actions=[icp_matching_node])

    return [delayed_icp]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_robots',
            default_value='2',
            description='統合するロボット台数 (simulation_world.launch.py と合わせる)'
        ),
        OpaqueFunction(function=launch_setup),
    ])
