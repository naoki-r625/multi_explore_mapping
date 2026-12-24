#!/usr/bin/env python3
"""
Sensor Move-Base Explore Launch File
=====================================
センサーベース探査(LiDARのギャップ検出によるフロンティア選択)だが、
移動はVFHで自前のcmd_velを出すのではなくNav2(navigate_to_pose)に任せる。
frontier_explore.launch.py と全く同じNav2ノード構成(nav2_launch_common.
make_nav2_nodes経由)を使う。局所的な障害物回避はNav2のcontroller_server +
costmapが行う(sensor_explore_node のような VFH によるcmd_vel直接制御はしない)。

起動順序:
  1. simulation_world.launch.py   (Gazebo + SLAM)
  2. map_matching.launch.py       (ICP地図統合。Voronoi分割がこの /map を参照する)
  3. sensor_mb_explore.launch.py  (このファイル)
"""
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

    # センサーベース探査(ギャップ検出)のパラメータ。sensor_explore_node /
    # adaptive_explore.launch.py の SENSOR_PARAMS と揃えてある
    # (linear_speed/angular_speedはcmd_vel直接制御用だったのでここでは不要)。
    common_params = {
        'use_sim_time':          True,
        'safe_distance':         0.5,
        'vfh_threshold':         1.5,
        'valley_min_deg':       30.0,
        'robot_radius':         0.13,
        'emergency_dist':        0.22,
        'front_cone_deg':       30.0,
        # 分岐点検出(docs/gap_extraction_spec.md)。他はコード側のデフォルト
        # (golden データで検証済みの値)のままでよい。
        'gap_min_width':         0.6,
        'dup_radius':            1.5,
        'dup_time':            600.0,
        'frontier_ttl':        300.0,
        'odom_frame':          'map',
        'global_frame':        'map',
        'use_voronoi_partition': True,
        'filter_explored_frontiers': True,
        'merged_map_topic':    '/map',
        'explored_obstacle_threshold': 50,
        'progress_timeout':    300.0,
        'stall_timeout_sec':    10.0,
        'stall_min_move_m':      0.3,
        'path_cost_scale':       1.0,   # 距離の重み。大きいほど近くの目標を優先する
        'blacklist_radius':      1.0,
        'blacklist_clear_sec':  60.0,
    }

    # voronoi_partition_node: 統合地図上でロボットごとの担当領域(Voronoi)を計算し、
    # /<robot>/voronoi_mask として配信する。frontier_explore.launch.py と同じ設定
    # (詳細は docs/voronoi_partition.md)。
    voronoi_params = {
        'use_sim_time':          True,
        'global_frame':          'map',
        'base_frame_suffix':     'base_footprint',
        'map_topic':              '/map',   # icp_map_matching_node が配信する統合地図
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

    sensor_mb_nodes = [
        Node(
            package='multi_explore_mapping',
            executable='sensor_mb_explore_node',
            name='sensor_mb_explore',
            namespace=robot,
            output='screen',
            parameters=[common_params],
            remappings=[
                ('navigate_to_pose', f'/{robot}/navigate_to_pose'),
                ('scan', 'scan_filtered'),
                *TF_REMAP,
            ],
        )
        for robot in names
    ]

    # SLAMが安定してからNav2 + 探査を開始する
    delayed_explorers = TimerAction(period=20.0, actions=sensor_mb_nodes)

    return [
        *nav2_actions,
        voronoi_node,
        delayed_explorers,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='2', description='起動するロボット台数'),
        DeclareLaunchArgument(
            'map_mode', default_value='merged',
            description='global_costmapが参照する地図 [merged: icp統合/map | own: 自分のSLAM地図]'),
        OpaqueFunction(function=launch_setup),
    ])
