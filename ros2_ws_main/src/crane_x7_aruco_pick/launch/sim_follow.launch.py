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
実機なしでマーカ追従を検証するためのlaunch.

模擬ハードウェア（use_mock_components）、偽のマーカTF、RViz、追従ノードを
まとめて起動する。カメラもArUco検出も使わないので、マーカの位置・姿勢を
引数で正確に指定できる（実機では再現しにくい傾き角の切り分けに向く）。

  ros2 launch crane_x7_aruco_pick sim_follow.launch.py \
    marker_x:=0.30 marker_y:=0.05 marker_roll_deg:=10 marker_yaw_deg:=60

注意: demo.launch.py と同時に起動しないこと（controller_managerが衝突する）。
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


def _float_param(arg_name):
    """起動引数をdouble型のパラメータとして渡す."""
    return ParameterValue(LaunchConfiguration(arg_name), value_type=float)


def generate_launch_description():
    args = [
        # --- 偽マーカの配置 ---
        DeclareLaunchArgument(
            'marker_x', default_value='0.30',
            description='偽マーカのbase_link基準のx [m]。'),
        DeclareLaunchArgument(
            'marker_y', default_value='0.05',
            description='偽マーカのy [m]。'),
        DeclareLaunchArgument(
            'marker_z', default_value='0.05',
            description='偽マーカのz [m]。机の上なら0.05程度。'),
        DeclareLaunchArgument(
            'marker_roll_deg', default_value='0.0',
            description='偽マーカの傾き [deg]。法線がずれるので追従目標も動く。'),
        DeclareLaunchArgument(
            'marker_pitch_deg', default_value='0.0',
            description='偽マーカのpitch [deg]。'),
        DeclareLaunchArgument(
            'marker_yaw_deg', default_value='0.0',
            description='偽マーカのyaw [deg]。手先の回転だけが変わる。'),
        DeclareLaunchArgument(
            'marker_frame', default_value='marker_0',
            description='偽マーカのTFフレーム名。追従ノードの対象と一致させる。'),
        # --- 追従ノードの設定 ---
        DeclareLaunchArgument(
            'dry_run', default_value='false',
            description='シミュレーションなので既定でfalse（実際に動かす）。'),
        DeclareLaunchArgument(
            'hover_offset', default_value='0.25',
            description='マーカ表面から法線方向に離す距離 [m]。'),
        DeclareLaunchArgument(
            'planning_time', default_value='2.0',
            description='1回の計画に許す時間 [s]。失敗が多いなら増やす。'),
        DeclareLaunchArgument(
            'velocity_scale', default_value='0.2',
            description='速度スケール。シミュレーションなら上げてもよい。'),
        DeclareLaunchArgument(
            'move_threshold', default_value='0.02',
            description='再計画する位置変化の閾値 [m]。'),
        DeclareLaunchArgument(
            'rotate_threshold', default_value='10.0',
            description='再計画する姿勢変化の閾値 [deg]。'),
        DeclareLaunchArgument(
            'cost_mode', default_value='weighted',
            description=(
                '理想から譲る優先順。'
                'weighted / angle_first / distance_first。'
            )),
        DeclareLaunchArgument(
            'max_tilt_deg', default_value='40.0',
            description='法線から何degまでずれることを許すか。'),
        DeclareLaunchArgument(
            'tilt_step_deg', default_value='5.0',
            description='ずれ角の刻み [deg]。'),
        DeclareLaunchArgument(
            'distance_tolerance', default_value='0.0',
            description='距離を譲る幅 [m]。0なら距離は動かさない。'),
        DeclareLaunchArgument(
            'distance_cost_per_m', default_value='100.0',
            description='weightedの交換レート [deg/m]。'),
        # --- その他 ---
        DeclareLaunchArgument(
            'ik_timeout', default_value='0.005',
            description=(
                'IKソルバの打ち切り時間 [s]。'
                'crane_x7_moveit_config の kinematics.yaml の'
                'kinematics_solver_timeout を上書きする（既定0.005は短い）。'
            )),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description=(
                'move_groupとRVizを起動するか。'
                'falseだと追従ノードのみで軽く動く（MoveItPyは'
                'move_groupを必要としない）。'
            )),
        DeclareLaunchArgument(
            'node_delay', default_value='10.0',
            description=(
                '追従ノードの起動を遅らせる時間 [s]。'
                'controller_managerの準備前に起動すると'
                'MoveItPyが現在姿勢を取れずに失敗する。'
            )),
    ]

    # --- 模擬ハードウェア（robot_state_publisher + controller_manager）---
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

    # --- 偽のマーカTF（base_link直下に張るのでTF連鎖が成立する）---
    fake_marker = Node(
        name='fake_marker_tf',
        package='tf2_ros',
        executable='static_transform_publisher',
        output='log',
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

    # --- MoveItの設定（follow_marker.launch.py と同じ組み立て）---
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
    config_dict = moveit_config.to_dict()

    # --- move_group と RViz ---
    # 追従ノード自体はMoveItPyがプランナを内包するのでmove_groupを必要としない。
    # ただしRVizのMotionPlanningパネルはmove_groupがpublishする
    # プランニングシーンとSRDFを使うため、これが無いと
    # 「No Planning Scene Loaded」になる。
    move_group_and_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('crane_x7_moveit_config'),
            '/launch/run_move_group.launch.py',
        ]),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        launch_arguments={
            'use_mock_components': 'true',
            'use_d435': 'true',
            'rviz_config': get_package_share_directory('crane_x7_aruco_pick')
            + '/config/pick.rviz',
        }.items(),
    )

    follow_node = Node(
        name='follow_marker',
        package='crane_x7_aruco_pick',
        executable='follow_marker',
        output='screen',
        parameters=[
            config_dict,
            {
                'marker_frame': LaunchConfiguration('marker_frame'),
                'dry_run': ParameterValue(
                    LaunchConfiguration('dry_run'), value_type=bool),
                'hover_offset': _float_param('hover_offset'),
                'planning_time': _float_param('planning_time'),
                'velocity_scale': _float_param('velocity_scale'),
                'acceleration_scale': _float_param('velocity_scale'),
                'move_threshold': _float_param('move_threshold'),
                'rotate_threshold': _float_param('rotate_threshold'),
                'cost_mode': LaunchConfiguration('cost_mode'),
                'max_tilt_deg': _float_param('max_tilt_deg'),
                'tilt_step_deg': _float_param('tilt_step_deg'),
                'distance_tolerance': _float_param('distance_tolerance'),
                'distance_cost_per_m': _float_param('distance_cost_per_m'),
                'ik_timeout': _float_param('ik_timeout'),
            },
            # kinematics.yaml の値を上書きする（切り分け用）
            {
                'robot_description_kinematics.arm.kinematics_solver_timeout':
                    _float_param('ik_timeout'),
            },
        ],
    )

    return LaunchDescription(args + [
        mock_control,
        fake_marker,
        move_group_and_rviz,
        # controller_managerが立ち上がるまで追従ノードを待たせる
        TimerAction(
            period=LaunchConfiguration('node_delay'),
            actions=[follow_node],
        ),
    ])
