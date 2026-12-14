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
実機なしでアームのスキルサーバを試すためのlaunch.

模擬ハードウェア（use_mock_components）、move_group、偽のマーカTF、arm_skill_server を
まとめて起動する。BT は別端末で bt_executor を起動して呼ぶ。

  ros2 launch crane_x7_aruco_pick sim_arm_skills.launch.py marker_roll_deg:=10

カードの中心へ正対するとき（偽の四隅マーカ 4 個と card_tf を起動する）:

  ros2 launch crane_x7_aruco_pick sim_arm_skills.launch.py use_fake_card:=true \
    marker_frame:=card_center view_link:=camera_infra1_optical_frame approach_yaw:=90.0

注意: demo.launch.py や sim_follow.launch.py と同時に起動しないこと。
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable,
    TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 偽マーカの姿勢は[deg]で受け取り、static_transform_publisherには[rad]で渡す
_DEG_TO_RAD = ' * 0.017453292519943295'

# 偽のカードの四隅マーカ（PDF の配置で 左上 1・右上 2・右下 3・左下 4）の、カードの中心からの位置 [m]。
# 210 x 148.5 mm の紙、余白 8 mm、マーカ 30 mm のとき、マーカの中心どうしは 164 x 102.5 mm
_CARD_HALF_WIDTH = 0.082
_CARD_HALF_HEIGHT = 0.05125
_CARD_MARKERS = {
    1: (-_CARD_HALF_WIDTH, _CARD_HALF_HEIGHT),
    2: (_CARD_HALF_WIDTH, _CARD_HALF_HEIGHT),
    3: (_CARD_HALF_WIDTH, -_CARD_HALF_HEIGHT),
    4: (-_CARD_HALF_WIDTH, -_CARD_HALF_HEIGHT),
}


def _deg_to_rad(arg_name):
    """[deg]の起動引数を[rad]の文字列に変換する置換を返す."""
    return PythonExpression([LaunchConfiguration(arg_name), _DEG_TO_RAD])


def _move_group(use_rviz):
    """
    move_group を模擬ハードウェア用に起動する（crane_x7_moveit_config の run_move_group.launch.py）.

    run_move_group.launch.py は RViz も必ず起動するので、use_rviz が false のときは
    DISPLAY を空にして、RViz だけ起動直後に終わらせる（エラーが 1 行出るが move_group は動く）。
    """
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('crane_x7_moveit_config'),
            '/launch/run_move_group.launch.py',
        ]),
        launch_arguments={
            'use_mock_components': 'true',
            'use_d435': 'true',
            'rviz_config': get_package_share_directory('crane_x7_aruco_pick')
            + '/config/pick.rviz',
        }.items(),
    )
    return GroupAction(scoped=True, actions=[
        SetEnvironmentVariable('DISPLAY', '', condition=UnlessCondition(use_rviz)),
        include,
    ])


def generate_launch_description():
    args = [
        DeclareLaunchArgument('marker_x', default_value='0.30'),
        DeclareLaunchArgument('marker_y', default_value='0.05'),
        DeclareLaunchArgument('marker_z', default_value='0.05'),
        DeclareLaunchArgument('marker_roll_deg', default_value='0.0'),
        DeclareLaunchArgument('marker_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('marker_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument(
            'use_fake_marker', default_value='true',
            description=(
                '偽のマーカTF（静的）を出すか。BTのモック（manipulator_bt_mocks）が'
                '紙の差し替えを真似たTFを出すときは false にする。')),
        DeclareLaunchArgument(
            'marker_frame', default_value='marker_0',
            description='偽マーカのTFフレーム名。BT の target_frame と一致させる。'),
        DeclareLaunchArgument(
            'use_fake_card', default_value='false',
            description=(
                '四隅マーカ 4 個の偽 TF（marker_1〜4）と card_tf を起動する。'
                'カードの中心は marker_x などで指定する。marker_frame:=card_center と使う。')),
        DeclareLaunchArgument(
            'view_link', default_value='',
            description='視点の目標を合わせる座標系（arm_skill_server.launch.py と同じ）。'),
        DeclareLaunchArgument(
            'approach_yaw', default_value='-90.0',
            description='view_link を光軸まわりに回す量 [deg]。'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='RViz を出すか（move_group と一緒に起動する）。'),
        DeclareLaunchArgument(
            'velocity_scale', default_value='0.5',
            description='シミュレーションなので速めにしている。'),
        DeclareLaunchArgument(
            'node_delay', default_value='12.0',
            description=(
                'サーバの起動を遅らせる時間 [s]。controller_managerの準備前に'
                '動かそうとすると、最初の動作が失敗する。')),
    ]

    mock_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('crane_x7_control'),
            '/launch/crane_x7_control.launch.py',
        ]),
        launch_arguments={
            'use_mock_components': 'true',
            'use_d435': 'true',
        }.items(),
    )

    fake_marker = Node(
        name='fake_marker_tf',
        package='tf2_ros',
        executable='static_transform_publisher',
        output='log',
        # 偽のカードを出すときは出さない（card_center は card_tf が出す）
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_fake_marker'), "' == 'true' and '",
            LaunchConfiguration('use_fake_card'), "' != 'true'"])),
        arguments=[
            '--x', LaunchConfiguration('marker_x'),
            '--y', LaunchConfiguration('marker_y'),
            '--z', LaunchConfiguration('marker_z'),
            '--roll', _deg_to_rad('marker_roll_deg'),
            '--pitch', _deg_to_rad('marker_pitch_deg'),
            '--yaw', _deg_to_rad('marker_yaw_deg'),
            '--frame-id', 'base_link',
            '--child-frame-id', LaunchConfiguration('marker_frame'),
        ],
    )

    # 偽のカード: base_link → fake_card（中心）→ marker_1〜4
    use_fake_card = IfCondition(LaunchConfiguration('use_fake_card'))
    fake_card = [Node(
        name='fake_card_tf',
        package='tf2_ros',
        executable='static_transform_publisher',
        output='log',
        condition=use_fake_card,
        arguments=[
            '--x', LaunchConfiguration('marker_x'),
            '--y', LaunchConfiguration('marker_y'),
            '--z', LaunchConfiguration('marker_z'),
            '--roll', _deg_to_rad('marker_roll_deg'),
            '--pitch', _deg_to_rad('marker_pitch_deg'),
            '--yaw', _deg_to_rad('marker_yaw_deg'),
            '--frame-id', 'base_link',
            '--child-frame-id', 'fake_card',
        ],
    )]
    for marker_id, (x, y) in _CARD_MARKERS.items():
        fake_card.append(Node(
            name=f'fake_card_marker_{marker_id}_tf',
            package='tf2_ros',
            executable='static_transform_publisher',
            output='log',
            condition=use_fake_card,
            arguments=[
                '--x', str(x), '--y', str(y), '--z', '0.0',
                '--frame-id', 'fake_card',
                '--child-frame-id', f'marker_{marker_id}',
            ],
        ))
    # カメラの光学座標系は URDF に無く、実機ではカメラのドライバが TF で出す。
    # ドライバの代わりに、D435 の公称値（camera_link と同じ位置）で出す
    fake_camera = Node(
        name='fake_camera_infra1_tf',
        package='tf2_ros',
        executable='static_transform_publisher',
        output='log',
        arguments=[
            '--roll', '-1.5707963267948966', '--yaw', '-1.5707963267948966',
            '--frame-id', 'camera_link',
            '--child-frame-id', 'camera_infra1_optical_frame',
        ],
    )

    card_node = Node(
        name='card_tf',
        package='crane_x7_aruco_pick',
        executable='card_tf',
        output='screen',
        condition=use_fake_card,
        parameters=[{'reference_frame': 'base_link'}],
    )

    arm_skill_server = Node(
        name='arm_skill_server',
        package='crane_x7_aruco_pick',
        executable='arm_skill_server',
        output='screen',
        parameters=[
            {
                'velocity_scale': ParameterValue(
                    LaunchConfiguration('velocity_scale'), value_type=float),
                'marker_frame': LaunchConfiguration('marker_frame'),
                'view_link': LaunchConfiguration('view_link'),
                'approach_yaw': ParameterValue(
                    LaunchConfiguration('approach_yaw'), value_type=float),
            },
        ],
    )

    return LaunchDescription(args + fake_card + [
        mock_control,
        _move_group(LaunchConfiguration('use_rviz')),
        fake_marker,
        fake_camera,
        card_node,
        TimerAction(
            period=LaunchConfiguration('node_delay'),
            actions=[arm_skill_server],
        ),
    ])
