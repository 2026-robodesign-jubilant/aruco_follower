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

模擬ハードウェア（use_mock_components）、偽のマーカTF、arm_skill_server を
まとめて起動する。BT は別端末で bt_executor を起動して呼ぶ。

  ros2 launch crane_x7_aruco_pick sim_arm_skills.launch.py marker_roll_deg:=10

注意: demo.launch.py や sim_follow.launch.py と同時に起動しないこと。
"""

from ament_index_python.packages import get_package_share_directory
from crane_x7_description.robot_description_loader import RobotDescriptionLoader
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

# 偽マーカの姿勢は[deg]で受け取り、static_transform_publisherには[rad]で渡す
_DEG_TO_RAD = ' * 0.017453292519943295'


def _deg_to_rad(arg_name):
    """[deg]の起動引数を[rad]の文字列に変換する置換を返す."""
    return PythonExpression([LaunchConfiguration(arg_name), _DEG_TO_RAD])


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
        condition=IfCondition(LaunchConfiguration('use_fake_marker')),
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

    description_loader = RobotDescriptionLoader()
    description_loader.use_d435 = 'true'
    description_loader.use_mock_components = 'true'
    moveit_config = (
        MoveItConfigsBuilder('crane_x7')
        .moveit_cpp(
            file_path=get_package_share_directory('crane_x7_aruco_pick')
            + '/config/moveit_py.yaml'
        )
        .to_moveit_configs()
    )
    moveit_config.robot_description = {
        'robot_description': description_loader.load()
    }

    arm_skill_server = Node(
        name='arm_skill_server',
        package='crane_x7_aruco_pick',
        executable='arm_skill_server',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {
                'velocity_scale': ParameterValue(
                    LaunchConfiguration('velocity_scale'), value_type=float),
            },
        ],
    )

    return LaunchDescription(args + [
        mock_control,
        fake_marker,
        TimerAction(
            period=LaunchConfiguration('node_delay'),
            actions=[arm_skill_server],
        ),
    ])
