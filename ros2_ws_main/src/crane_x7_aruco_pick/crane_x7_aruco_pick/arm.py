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

"""MoveItPyを使ったCRANE-X7のアーム / グリッパ制御."""

import math

from geometry_msgs.msg import Pose, PoseStamped
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_msgs.msg import Constraints, JointConstraint
from scipy.spatial.transform import Rotation


class ArmController:
    """planning group 'arm' / 'gripper' をまとめて扱うラッパ."""

    ARM_GROUP = 'arm'
    GRIPPER_GROUP = 'gripper'

    # 目標ポーズを与える座標系と、その目標に合わせるリンク。
    # 注意: END_EFFECTOR_LINKは指先ではなくグリッパの根元なので、
    # 実際に掴む高さにはおよそ+0.05mのオフセットが必要になる。
    GOAL_FRAME = 'crane_x7_mounting_plate_link'
    END_EFFECTOR_LINK = 'crane_x7_gripper_base_link'

    # カメラで作業領域を見渡す待機姿勢 [deg]
    # （crane_x7_examples_py の pick_and_place_tf.py と同じ値）
    WATCH_POSE_DEG = (0.0, 90.0, 0.0, -160.0, 0.0, -50.0, 90.0)

    # グリッパ開閉角度 [deg]
    GRIPPER_OPEN_DEG = 60.0
    GRIPPER_CLOSE_DEG = 0.0

    def __init__(self, logger, moveit_node_name='arm_controller_moveit',
                 velocity_scale=0.2, acceleration_scale=0.2,
                 planning_time=2.0, ik_timeout=0.005):
        self._logger = logger
        self._ik_timeout = ik_timeout

        self._robot = MoveItPy(node_name=moveit_node_name)
        self._arm = self._robot.get_planning_component(self.ARM_GROUP)
        self._gripper = self._robot.get_planning_component(self.GRIPPER_GROUP)
        self._robot_model = self._robot.get_robot_model()

        # 'ompl_rrtc' は config/moveit_py.yaml のトップレベルキーと対応する
        self._arm_params = PlanRequestParameters(self._robot, 'ompl_rrtc')
        self._arm_params.max_velocity_scaling_factor = velocity_scale
        self._arm_params.max_acceleration_scaling_factor = acceleration_scale
        self._arm_params.planning_time = planning_time

        self._gripper_params = PlanRequestParameters(self._robot, 'ompl_rrtc')

        self._logger.info(
            f'MoveItPy初期化完了 (速度{velocity_scale:.2f} '
            f'加速度{acceleration_scale:.2f} 計画時間{planning_time:.1f}s)')

    def move_to_named_pose(self, configuration_name):
        """SRDFに定義された姿勢名（home, vertical）へ動かす."""
        self._arm.set_start_state_to_current_state()
        self._arm.set_goal_state(configuration_name=configuration_name)
        return self._plan_and_execute(
            self._arm, self._arm_params, f'名前付き姿勢 {configuration_name}')

    def move_to_watch_pose(self, joint_deg=None):
        """カメラで作業領域を見渡す待機姿勢へ動かす。joint_degで差し替え可能."""
        if joint_deg is None:
            joint_deg = self.WATCH_POSE_DEG
        joint_values = [math.radians(deg) for deg in joint_deg]
        return self.move_to_joint_values(joint_values)

    def move_to_joint_values(self, joint_values):
        """関節角[rad]を直接指定して動かす."""
        robot_state = RobotState(self._robot_model)
        robot_state.set_joint_group_positions(self.ARM_GROUP, joint_values)
        self._arm.set_start_state_to_current_state()
        self._arm.set_goal_state(robot_state=robot_state)
        return self._plan_and_execute(
            self._arm, self._arm_params, '関節角目標')

    def move_to_pose(self, x, y, z, roll, pitch, yaw):
        """位置[m]・姿勢[deg]を指定してEND_EFFECTOR_LINKを合わせる."""
        quat = Rotation.from_euler(
            'xyz', [roll, pitch, yaw], degrees=True).as_quat()
        return self.move_to_pose_quat(x, y, z, quat)

    def ik_feasible(self, x, y, z, quat):
        """
        その手先位置姿勢に逆運動学の解があるかを返す.

        計画は投げないので1回5ms程度。候補を絞ってから計画したいときに使う。
        解があっても経路が取れるとは限らない点に注意。
        """
        robot_state = RobotState(self._robot_model)
        robot_state.set_to_default_values()
        return bool(robot_state.set_from_ik(
            self.ARM_GROUP, self._pose_msg(x, y, z, quat),
            self.END_EFFECTOR_LINK, self._ik_timeout))

    @staticmethod
    def _pose_msg(x, y, z, quat):
        """位置[m]とクォータニオン(x, y, z, w)からPoseを作る."""
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.x = float(quat[0])
        pose.orientation.y = float(quat[1])
        pose.orientation.z = float(quat[2])
        pose.orientation.w = float(quat[3])
        return pose

    def move_to_pose_quat(self, x, y, z, quat):
        """位置[m]・クォータニオン(x, y, z, w)を指定してEND_EFFECTOR_LINKを合わせる."""
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = self.GOAL_FRAME
        goal_pose.pose = self._pose_msg(x, y, z, quat)

        self._arm.set_start_state_to_current_state()
        self._arm.set_goal_state(
            pose_stamped_msg=goal_pose, pose_link=self.END_EFFECTOR_LINK)
        return self._plan_and_execute(
            self._arm, self._arm_params,
            f'ポーズ目標 xyz=[{x:+.3f}, {y:+.3f}, {z:+.3f}]')

    def move_gripper(self, angle_deg):
        """グリッパを角度[deg]を指定して開閉する."""
        robot_state = RobotState(self._robot_model)
        robot_state.set_joint_group_positions(
            self.GRIPPER_GROUP, [math.radians(angle_deg)])
        self._gripper.set_start_state_to_current_state()
        self._gripper.set_goal_state(robot_state=robot_state)
        return self._plan_and_execute(
            self._gripper, self._gripper_params,
            f'グリッパ {angle_deg:.0f}deg')

    def set_joint_constraints(self):
        """肘が机や自身に突っ込む解を抑えるため、2関節に可動制限をかける."""
        constraints = Constraints()
        constraints.name = 'arm_constraints'

        for joint_name, tolerance_deg, weight in (
            ('crane_x7_lower_arm_fixed_part_joint', 30.0, 1.0),
            ('crane_x7_upper_arm_revolute_part_twist_joint', 30.0, 0.8),
        ):
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = joint_name
            joint_constraint.position = 0.0
            joint_constraint.tolerance_above = math.radians(tolerance_deg)
            joint_constraint.tolerance_below = math.radians(tolerance_deg)
            joint_constraint.weight = weight
            constraints.joint_constraints.append(joint_constraint)

        self._arm.set_path_constraints(constraints)
        self._logger.info('関節可動制限を設定')

    def clear_joint_constraints(self):
        """設定した関節可動制限を解除する."""
        self._arm.clear_path_constraints()

    def _plan_and_execute(self, component, params, what):
        """計画して実行する。計画に失敗したらFalseを返す."""
        plan_result = component.plan(single_plan_parameters=params)
        if not plan_result:
            # 同じ目標で失敗し続けるとログが埋まるので間引く
            self._logger.warn(f'{what}: 計画に失敗',
                              throttle_duration_sec=5.0)
            return False

        self._logger.info(f'{what}: 実行')
        self._robot.execute(plan_result.trajectory, controllers=[])
        return True
