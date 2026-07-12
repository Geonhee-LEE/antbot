# Copyright 2026 ROBOTIS AI CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Author: Jaehong Oh

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('antbot_navigation')

    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='sim',
        choices=['sim', 'real'],
        description='Operating mode: sim (Gazebo) or real (physical robot)')

    map_arg = DeclareLaunchArgument(
        'map',
        description='Full path to the map YAML file')

    localization_arg = DeclareLaunchArgument(
        'localization',
        default_value='2d',
        choices=['2d', '3d'],
        description='Localization source: 2d (AMCL, /scan_0) or '
                    '3d (LIO-SAM global localization, 3D lidar + IMU)')

    mode = LaunchConfiguration('mode')
    map_yaml = LaunchConfiguration('map')
    localization = LaunchConfiguration('localization')
    use_amcl = PythonExpression(["'", localization, "' == '2d'"])
    use_liosam = PythonExpression(["'", localization, "' == '3d'"])

    # Resolve config paths based on mode
    config_dir = PathJoinSubstitution([pkg_dir, 'config', mode])
    nav2_params_file = PathJoinSubstitution([config_dir, 'nav2_params.yaml'])

    use_sim_time = PythonExpression(["'", mode, "' == 'sim'"])

    # =========================================================================
    # REAL MODE ARCHITECTURE (Simplified):
    # - Odometry: Swerve controller only (no EKF, no IMU fusion)
    # - TF: Swerve controller publishes odom→base_link directly (enable_odom_tf=true by default)
    # - LiDAR: Front LiDAR (/scan_0) only (no merger, no back LiDAR)
    #
    # This configuration prioritizes stability and simplicity over sensor fusion.
    # =========================================================================

    # Map server - loads pre-saved map
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[nav2_params_file,
                    {'yaml_filename': map_yaml,
                     'use_sim_time': use_sim_time}])

    # ── localization:=2d (AMCL) ─────────────────────────────────────────────
    # - Subscribes to /scan_0 (front LiDAR) via nav2_params.yaml
    # - Publishes map→odom TF
    # - Requires odom→base_link TF from the swerve controller
    #   (enable_odom_tf: true in the controller config)
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        condition=IfCondition(use_amcl),
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}])

    # Lifecycle manager for localization nodes (2d: map_server + amcl)
    lifecycle_manager_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        condition=IfCondition(use_amcl),
        parameters=[nav2_params_file, {'use_sim_time': use_sim_time}])

    # ── localization:=3d (LIO-SAM global localization) ──────────────────────
    # - Loads the PCD map set by loadMapFileDir in lio-sam params.yaml
    #   (globalLocalizationFlag must be true there)
    # - Publishes map→odom TF (global ICP) and odom→base_link TF (lidar-
    #   inertial odometry), so the swerve controller must NOT publish the
    #   odom TF (enable_odom_tf: false in the controller config)
    # - Initial pose comes from RViz "2D Pose Estimate" (/initialpose),
    #   same tool as AMCL
    liosam_params = os.path.join(
        get_package_share_directory('lio_sam_with_global_localization'),
        'config', 'params.yaml')

    lio_sam_node = Node(
        package='lio_sam_with_global_localization',
        executable='lio_sam_node',
        name='lio_sam_node',
        output='screen',
        condition=IfCondition(use_liosam),
        parameters=[liosam_params, {'use_sim_time': use_sim_time}])

    # Lifecycle manager for localization nodes (3d: map_server only; the
    # lio_sam lifecycle node is driven by the explicit transitions below)
    lifecycle_manager_localization_3d = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        condition=IfCondition(use_liosam),
        parameters=[nav2_params_file,
                    {'use_sim_time': use_sim_time,
                     'node_names': ['map_server']}])

    # lio_sam_node is a lifecycle node that nothing transitions automatically;
    # configure (loads the PCD map) then activate (starts localize thread).
    liosam_configure = ExecuteProcess(
        cmd=['ros2', 'lifecycle', 'set', '/lio_sam_node', 'configure'],
        output='screen',
        condition=IfCondition(use_liosam))

    liosam_activate_after_configure = RegisterEventHandler(
        OnProcessExit(
            target_action=liosam_configure,
            on_exit=[ExecuteProcess(
                cmd=['ros2', 'lifecycle', 'set', '/lio_sam_node', 'activate'],
                output='screen')]))

    delayed_liosam_transitions = TimerAction(
        period=8.0,
        actions=[
            liosam_configure,
            liosam_activate_after_configure,
        ],
        condition=IfCondition(use_liosam))

    # Delay localization nodes to ensure swerve controller TF is ready
    delayed_localization = TimerAction(
        period=2.0,
        actions=[
            map_server_node,
            amcl_node,
            lifecycle_manager_localization,
            lio_sam_node,
            lifecycle_manager_localization_3d,
        ])

    return LaunchDescription([
        mode_arg,
        map_arg,
        localization_arg,
        delayed_localization,
        delayed_liosam_transitions,
    ])
