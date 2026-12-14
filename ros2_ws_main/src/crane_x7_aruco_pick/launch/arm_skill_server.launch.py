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
同時に起動しないこと（どちらも MoveItPy を持つ）。

前提: 別端末で demo.launch.py を use_d435:=true で起動済みであること。
  ros2 launch crane_x7_examples demo.launch.py \
    port_name:=/dev/ttyUSB0 use_d435:=true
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
    ]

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

    arm_skill_server = Node(
        name='arm_skill_server',
        package='crane_x7_aruco_pick',
        executable='arm_skill_server',
        output='screen',
        parameters=[
            config_dict,
            {
                'hover_offset': ParameterValue(
                    LaunchConfiguration('hover_offset'), value_type=float),
                'velocity_scale': ParameterValue(
                    LaunchConfiguration('velocity_scale'), value_type=float),
            },
        ],
    )

    return LaunchDescription(args + [aruco_node, corners_node, arm_skill_server])
