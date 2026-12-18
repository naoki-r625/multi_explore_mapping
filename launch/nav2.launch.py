#!/usr/bin/env python3
"""
Nav2 Multi-Robot Launch File
=============================
config/nav2_shared_params.yaml (全ロボット共通) + nav2_launch_common が
ロボットごとに生成する小さな上書きyamlを使って、num_robots台分の名前空間で
Nav2を起動する。

起動順序:
  1. simulation_world.launch.py  (Gazebo + SLAM)
  2. map_matching.launch.py      (ICP 地図統合)
  3. nav2.launch.py              (このファイル)  ← /robot_*/navigate_to_pose が立ち上がる
  4. frontier_explore.launch.py  (フロンティア探索)
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

from multi_explore_mapping.nav2_launch_common import robot_names, make_all_nav2_nodes


def launch_setup(context, *args, **kwargs):
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    map_mode = LaunchConfiguration('map_mode').perform(context)

    pkg_my = get_package_share_directory('multi_explore_mapping')
    shared_params_file = os.path.join(pkg_my, 'config', 'nav2_shared_params.yaml')

    nav2_actions = make_all_nav2_nodes(
        robot_names(num_robots), shared_params_file, map_mode=map_mode)

    return nav2_actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_robots',
            default_value='2',
            description='起動するロボット台数'
        ),
        DeclareLaunchArgument(
            'map_mode',
            default_value='merged',
            description='global_costmapが参照する地図 [merged: icp統合/map | own: 自分のSLAM地図]'
        ),
        OpaqueFunction(function=launch_setup),
    ])
