import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

from multi_explore_mapping.nav2_launch_common import TF_REMAP, robot_names, make_all_nav2_nodes


def launch_setup(context, *args, **kwargs):
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    map_mode = LaunchConfiguration('map_mode').perform(context)

    pkg_dir = get_package_share_directory('multi_explore_mapping')
    shared_params_file = os.path.join(pkg_dir, 'config', 'nav2_shared_params.yaml')

    names = robot_names(num_robots)
    nav2_actions = make_all_nav2_nodes(names, shared_params_file, map_mode=map_mode)

    # 共通パラメータ設定
    common_params = {
        'use_sim_time':      True,
        'global_frame':      'map',
        'planner_frequency': 2.0,
        'progress_timeout':  300.0,
        'stall_timeout_sec':  10.0,
        'stall_min_move_m':    0.3,
        'min_frontier_size': 0.5,
        'potential_scale':   1.5,   # 距離の重み。大きいほど近くの目標を優先する
        'gain_scale':        3.0,
        'backward_penalty_scale': 1.0,
        'visualize':         True,
        'blacklist_radius':  1.0,
        'blacklist_clear_sec': 60.0,
        'use_voronoi_partition': True,
    }

    # voronoi_partition_node: 統合地図上でロボットごとの担当領域(Voronoi)を計算し、
    # /<robot>/voronoi_mask として配信する。adaptive_explore.launch.py と同じ設定
    # (詳細は docs/voronoi_partition.md)。
    voronoi_params = {
        'use_sim_time':          True,
        'global_frame':          'map',
        'base_frame_suffix':     'base_footprint',
        'map_topic':              '/map',   # icp_map_matching_node が配信する統合地図
        # icp_map_matching_node の overlap_filter_margin の既定値(2.0m)と揃えて
        # いる。担当領域の境界に、常にICP対応点が取れるだけの重複帯を残すため。
        'buffer_width_m':          1.0,
        'recompute_period_sec':    5.0,
        'downsample_factor':         2,
        'obstacle_threshold':       50,
        'hysteresis_margin_m':     3.0,
        'robot_names':          names,
    }

    voronoi_node = Node(
        package='multi_explore_mapping',
        executable='voronoi_partition_node',
        name='voronoi_partition',
        output='screen',
        parameters=[voronoi_params],
    )

    # 【重要】トピックを共通の統合マップ(/map)をインフレーションさせた各Nav2グローバルコストマップに変更
    frontier_nodes = []
    for robot in names:
        peer_namespaces = [r for r in names if r != robot]
        frontier_nodes.append(
            Node(
                package='multi_explore_mapping',
                executable='frontier_explore_node',
                name='frontier_explorer',
                namespace=robot,
                output='screen',
                parameters=[{**common_params,
                             'robot_base_frame': f'{robot}/base_footprint',
                             'map_topic': f'/{robot}/global_costmap/costmap',
                             'peer_namespaces': peer_namespaces}],
                remappings=[
                    ('navigate_to_pose', f'/{robot}/navigate_to_pose'),
                    *TF_REMAP,
                ],
            )
        )

    delayed_frontiers = TimerAction(period=20.0, actions=frontier_nodes)

    return [
        *nav2_actions,
        voronoi_node,
        delayed_frontiers,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='2', description='起動するロボット台数'),
        DeclareLaunchArgument(
            'map_mode', default_value='merged',
            description='global_costmapが参照する地図 [merged: icp統合/map | own: 自分のSLAM地図]'),
        OpaqueFunction(function=launch_setup),
    ])
