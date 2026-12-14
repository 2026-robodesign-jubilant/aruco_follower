# Copyright 2026 YamamotoSoya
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

"""
アームのスキルサーバ（arm_skill_server）を、ArUco検出と一緒に起動する.

BT（manipulator_bt の bt_executor）から呼ばれる側。follow_marker.launch.py と
同時に起動しないこと（どちらも同じアームを動かす）。

計画・実行・IK・衝突の確認は move_group に頼む。move_group は起動済みの前提で、
MoveIt の設定はこの launch では渡さない。

前提: 別端末で demo.launch.py を use_d435:=true で起動済みであること。
  ros2 launch crane_x7_examples demo.launch.py \
    port_name:=/dev/ttyUSB0 use_d435:=true

カードの中心へ正対するとき（四隅マーカ 4 個が見えている前提）:
  use_card:=true marker_frame:=card_center marker_size:=0.030 \
  view_link:=camera_infra1_optical_frame approach_yaw:=90.0 \
  cam_base_topic:=/camera/infra1/image_rect_raw
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'marker_size', default_value='0.1125',
            description='印刷したマーカの黒い正方形一辺の実測値 [m]。'),
        DeclareLaunchArgument(
            'cam_base_topic', default_value='/camera/color/image_raw',
            description='カメラ画像のトピック。'),
        DeclareLaunchArgument(
            'marker_dict', default_value='4X4_50',
            description='マーカの辞書。'),
        DeclareLaunchArgument(
            'hover_offset', default_value='0.25',
            description='マーカ表面から法線方向に離す距離 [m]。'),
        DeclareLaunchArgument(
            'velocity_scale', default_value='0.2',
            description='goal で速度を指定しなかったときの速度スケール。'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='gazeboを使うときだけ true。'),
        DeclareLaunchArgument(
            'marker_frame', default_value='marker_0',
            description='follow_marker スキルで正対する TF フレーム。'),
        DeclareLaunchArgument(
            'view_link', default_value='',
            description='視点の目標を合わせる座標系。カメラの光学座標系にすると'
                        'マーカが画像の中心に来る。空なら手先（グリッパの根元）。'),
        DeclareLaunchArgument(
            'approach_yaw', default_value='-90.0',
            description='view_link を光軸まわりに回す量 [deg]。'),
        DeclareLaunchArgument(
            'use_detection', default_value='true',
            description='aruco_tracker と marker_corners を起動する。'
                        '偽の TF で試すときは false。'),
        DeclareLaunchArgument(
            'use_card', default_value='false',
            description='四隅マーカからカードの中心（card_center）を出す card_tf を起動する。'),
        DeclareLaunchArgument(
            'card_reference_frame', default_value='camera_infra1_optical_frame',
            description='card_tf がマーカを読む座標系（マーカの TF の親）。'),
    ]

    aruco_node = Node(
        condition=IfCondition(LaunchConfiguration('use_detection')),
        name='aruco_tracker',
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        output='screen',
        parameters=[{
            'cam_base_topic': LaunchConfiguration('cam_base_topic'),
            'marker_size': ParameterValue(
                LaunchConfiguration('marker_size'), value_type=float),
            'marker_dict': LaunchConfiguration('marker_dict'),
        }],
    )

    corners_node = Node(
        condition=IfCondition(LaunchConfiguration('use_detection')),
        name='marker_corners',
        package='crane_x7_aruco_pick',
        executable='marker_corners',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('cam_base_topic'),
            'marker_dict': LaunchConfiguration('marker_dict'),
        }],
    )

    arm_skill_server = Node(
        name='arm_skill_server',
        package='crane_x7_aruco_pick',
        executable='arm_skill_server',
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'hover_offset': ParameterValue(
                    LaunchConfiguration('hover_offset'), value_type=float),
                'velocity_scale': ParameterValue(
                    LaunchConfiguration('velocity_scale'), value_type=float),
                'marker_frame': LaunchConfiguration('marker_frame'),
                'view_link': LaunchConfiguration('view_link'),
                'approach_yaw': ParameterValue(
                    LaunchConfiguration('approach_yaw'), value_type=float),
            },
        ],
    )

    card_node = Node(
        condition=IfCondition(LaunchConfiguration('use_card')),
        name='card_tf',
        package='crane_x7_aruco_pick',
        executable='card_tf',
        output='screen',
        parameters=[{
            'reference_frame': LaunchConfiguration('card_reference_frame'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(
        args + [aruco_node, corners_node, card_node, arm_skill_server])
