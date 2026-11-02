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
ArUcoマーカ検出と追従ノードをまとめて起動する.

前提: 別端末で demo.launch.py を use_d435:=true で起動済みであること。
  ros2 launch crane_x7_examples demo.launch.py \
    port_name:=/dev/ttyUSB0 use_d435:=true \
    rviz_config:=<crane_x7_aruco_pickのshare>/config/pick.rviz
"""

from ament_index_python.packages import get_package_share_directory
from crane_x7_description.robot_description_loader import RobotDescriptionLoader
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    declare_marker_size = DeclareLaunchArgument(
        'marker_size',
        default_value='0.1125',
        description=(
            '印刷したマーカの黒い正方形一辺の実測値 [m]。'
            'create_marker -s は余白込みなので黒い部分はその75%。'
        ),
    )

    declare_cam_base_topic = DeclareLaunchArgument(
        'cam_base_topic',
        default_value='/camera/color/image_raw',
        description=(
            'demo.launch.py の use_d435:=true 経由ならこの名前。'
            'rs_launch.py を単独起動した場合は /camera/camera/color/image_raw。'
        ),
    )

    declare_marker_dict = DeclareLaunchArgument(
        'marker_dict',
        default_value='4X4_50',
        description=(
            'マーカの辞書。aruco_opencv と四隅配信ノードの両方に渡すので、'
            'ここを変えれば検出条件がずれない。'
        ),
    )

    declare_marker_frame = DeclareLaunchArgument(
        'marker_frame',
        default_value='marker_0',
        description='追従対象のマーカのTFフレーム名。',
    )

    declare_hover_offset = DeclareLaunchArgument(
        'hover_offset',
        default_value='0.25',
        description='マーカ表面から法線方向に離す距離 [m]。小さすぎると画角から外れる。',
    )

    declare_cost_mode = DeclareLaunchArgument(
        'cost_mode',
        default_value='weighted',
        description=(
            '理想から譲る優先順。weighted / angle_first / distance_first。'
            'weightedはdistance_cost_per_mで他の2つの間を連続的に動く。'
        ),
    )

    declare_max_tilt = DeclareLaunchArgument(
        'max_tilt_deg',
        default_value='40.0',
        description='法線から何degまでずれることを許すか。0なら正対のみ。',
    )

    declare_tilt_step = DeclareLaunchArgument(
        'tilt_step_deg',
        default_value='5.0',
        description=(
            'ずれ角の刻み [deg]。rotate_threshold をこの2倍以上にしないと'
            '境界でthetaが往復する。'
        ),
    )

    declare_distance_tolerance = DeclareLaunchArgument(
        'distance_tolerance',
        default_value='0.0',
        description='距離を譲る幅 [m]。0なら距離は動かさない。',
    )

    declare_distance_cost = DeclareLaunchArgument(
        'distance_cost_per_m',
        default_value='100.0',
        description='weightedの交換レート [deg/m]。100なら1cm譲る≒1deg譲る。',
    )

    declare_dry_run = DeclareLaunchArgument(
        'dry_run',
        default_value='true',
        description=(
            'true のあいだは目標座標をログに出すだけで追従しない。'
            '座標を確認したら false にする。'
        ),
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='gazeboを使うときだけ true。',
    )

    # URDFにD435を含める。含めないとカメラが衝突モデルに入らない
    description_loader = RobotDescriptionLoader()
    description_loader.use_d435 = 'true'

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

    # 下記Issue対応のためここでパラメータを設定する
    # https://github.com/moveit/moveit2/issues/2940#issuecomment-2401302214
    config_dict = moveit_config.to_dict()
    config_dict.update({'use_sim_time': LaunchConfiguration('use_sim_time')})

    aruco_node = Node(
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

    # 画像加工側へ渡す四隅の画素座標。姿勢推定を通さないので、
    # 平面マーカの姿勢反転あいまいさの影響を受けない
    corners_node = Node(
        name='marker_corners',
        package='crane_x7_aruco_pick',
        executable='marker_corners',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('cam_base_topic'),
            'marker_dict': LaunchConfiguration('marker_dict'),
        }],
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
                'hover_offset': ParameterValue(
                    LaunchConfiguration('hover_offset'), value_type=float),
                'dry_run': ParameterValue(
                    LaunchConfiguration('dry_run'), value_type=bool),
                'cost_mode': LaunchConfiguration('cost_mode'),
                'max_tilt_deg': ParameterValue(
                    LaunchConfiguration('max_tilt_deg'), value_type=float),
                'tilt_step_deg': ParameterValue(
                    LaunchConfiguration('tilt_step_deg'), value_type=float),
                'distance_tolerance': ParameterValue(
                    LaunchConfiguration('distance_tolerance'),
                    value_type=float),
                'distance_cost_per_m': ParameterValue(
                    LaunchConfiguration('distance_cost_per_m'),
                    value_type=float),
            },
        ],
    )

    return LaunchDescription([
        declare_marker_size,
        declare_cam_base_topic,
        declare_marker_dict,
        declare_marker_frame,
        declare_hover_offset,
        declare_cost_mode,
        declare_max_tilt,
        declare_tilt_step,
        declare_distance_tolerance,
        declare_distance_cost,
        declare_dry_run,
        declare_use_sim_time,
        aruco_node,
        corners_node,
        follow_node,
    ])
