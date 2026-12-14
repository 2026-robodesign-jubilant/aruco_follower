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
MoveItPyを使ったCRANE-X7のアーム / グリッパ制御.

動かすメソッドは結果を次の文字列で返す:
    SUCCEEDED   … 最後まで動いた
    PLAN_FAILED … 計画できなかった（アームは動いていない）
    CANCELED    … cancel() で止めた
    FAILED      … 実行に失敗した（コントローラの異常など）

cancel() は別スレッドから呼ぶ。実行中なら TrajectoryExecutionManager の
stop_execution で即座に止まる。計画中は止められないので、計画が終わった
時点で CANCELED を返し、動き出さない。
"""

import math
import threading

from geometry_msgs.msg import Pose, PoseStamped
from moveit.core.robot_state import RobotState
from moveit.core.robot_trajectory import RobotTrajectory
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.msg import RobotTrajectory as RobotTrajectoryMsg
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectoryPoint

SUCCEEDED = 'succeeded'
PLAN_FAILED = 'plan_failed'
CANCELED = 'canceled'
FAILED = 'failed'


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

    # follow_joint_path で使う関節速度の上限 [rad/s]（velocity_scale を掛ける）と、
    # 1区間の最短時間 [s]
    MOTION_MAX_JOINT_VELOCITY = 2.0
    MOTION_MIN_SEGMENT_SEC = 0.3
    # follow_joint_path の干渉チェックで経路を区切る刻み [deg]
    COLLISION_CHECK_STEP_DEG = 2.0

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
        self._arm_params.planning_time = planning_time
        self._gripper_params = PlanRequestParameters(self._robot, 'ompl_rrtc')
        # 呼ぶたびに velocity_scale を省略したときの値
        self.velocity_scale = velocity_scale
        self.acceleration_scale = acceleration_scale

        self._execution_manager = self._robot.get_trajectory_execution_manager()
        self._cancel_requested = threading.Event()

        self._logger.info(
            f'MoveItPy初期化完了 (速度{velocity_scale:.2f} '
            f'加速度{acceleration_scale:.2f} 計画時間{planning_time:.1f}s)')

    def cancel(self):
        """
        いまの動作を止める。別スレッドから呼ぶ.

        次に動かすメソッドを呼ぶ前に clear_cancel() で解除すること。
        """
        self._cancel_requested.set()
        self._execution_manager.stop_execution()

    def clear_cancel(self):
        """cancel() の要求を解除する。新しい動作を始める前に呼ぶ."""
        self._cancel_requested.clear()

    @property
    def cancel_requested(self):
        """cancel() が呼ばれ、まだ clear_cancel() されていないか."""
        return self._cancel_requested.is_set()

    def move_to_named_pose(self, configuration_name, velocity_scale=None):
        """SRDFに定義された姿勢名（home, vertical）へ動かす."""
        self._arm.set_start_state_to_current_state()
        # 未知の名前だとエラーログを出して False を返すだけで、そのまま
        # 計画すると現在の姿勢への「成功」になってしまう
        if self._arm.set_goal_state(configuration_name=configuration_name) is False:
            self._logger.warn(f'名前付き姿勢 {configuration_name} がSRDFに無い')
            return PLAN_FAILED
        return self._plan_and_execute(
            self._arm, self._arm_params, f'名前付き姿勢 {configuration_name}',
            velocity_scale)

    def move_to_watch_pose(self, joint_deg=None, velocity_scale=None):
        """カメラで作業領域を見渡す待機姿勢へ動かす。joint_degで差し替え可能."""
        if joint_deg is None:
            joint_deg = self.WATCH_POSE_DEG
        joint_values = [math.radians(deg) for deg in joint_deg]
        return self.move_to_joint_values(joint_values, velocity_scale)

    def move_to_joint_values(self, joint_values, velocity_scale=None):
        """関節角[rad]を直接指定して動かす."""
        robot_state = RobotState(self._robot_model)
        robot_state.set_joint_group_positions(self.ARM_GROUP, joint_values)
        self._arm.set_start_state_to_current_state()
        self._arm.set_goal_state(robot_state=robot_state)
        return self._plan_and_execute(
            self._arm, self._arm_params, '関節角目標', velocity_scale)

    def follow_joint_path(self, waypoints, velocity_scale=None):
        """
        関節角[rad]の列を、計画せずに1本の軌道として通る.

        現在の姿勢を始点に足し、各点で一度止まる軌道にする（各点の速度を0に
        するので、コントローラが3次補間でなめらかにつなぐ）。往復する動きは
        TOTGが扱えない（180度の折り返しは未対応）ため、時間は自分で割り当てる。
        点ごとに計画するより速いが、障害物を避ける経路は作らない。動く前に
        経路を細かく区切って干渉を調べ、ぶつかるなら動かずに PLAN_FAILED を返す。
        """
        scale = self.velocity_scale if velocity_scale is None else velocity_scale
        speed = self.MOTION_MAX_JOINT_VELOCITY * max(scale, 1e-3)

        msg = RobotTrajectoryMsg()
        msg.joint_trajectory.joint_names = list(
            self._robot_model.get_joint_model_group(
                self.ARM_GROUP).active_joint_model_names)
        previous = self.current_joint_values()
        collision = self._find_collision([previous] + list(waypoints))
        if collision is not None:
            self._logger.warn(
                f'関節角の列: {collision + 1}点目への途中で干渉するので動かさない')
            return PLAN_FAILED

        elapsed = 0.0
        for positions, is_start in [(previous, True)] + [(w, False) for w in waypoints]:
            if not is_start:
                largest = max(abs(a - b) for a, b in zip(positions, previous))
                # 速度0で始まり0で終わる3次補間は、最大速度が平均の1.5倍になる
                elapsed += max(1.5 * largest / speed, self.MOTION_MIN_SEGMENT_SEC)
                previous = positions
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in positions]
            point.velocities = [0.0] * len(point.positions)
            point.time_from_start.sec = int(elapsed)
            point.time_from_start.nanosec = int((elapsed % 1.0) * 1e9)
            msg.joint_trajectory.points.append(point)

        reference = RobotState(self._robot_model)
        reference.set_joint_group_positions(
            self.ARM_GROUP, self.current_joint_values())
        trajectory = RobotTrajectory(self._robot_model)
        trajectory.set_robot_trajectory_msg(reference, msg)
        # 実行時にどの planning group の軌道かを推定するのに使われる
        trajectory.joint_model_group_name = self.ARM_GROUP
        return self._execute(
            trajectory, f'関節角の列 {len(waypoints)}点 ({elapsed:.1f}s)')

    def _find_collision(self, path):
        """
        関節角の列を直線補間でたどり、干渉する区間の番号を返す（無ければNone）.

        補間の刻みは COLLISION_CHECK_STEP_DEG。グリッパなどアーム以外の関節は
        現在の値のまま調べる。
        """
        step = math.radians(self.COLLISION_CHECK_STEP_DEG)
        with self._robot.get_planning_scene_monitor().read_only() as scene:
            state = RobotState(self._robot_model)
            state.set_to_default_values()
            state.set_joint_group_positions(
                self.GRIPPER_GROUP,
                scene.current_state.get_joint_group_positions(self.GRIPPER_GROUP))
            for index, (start, end) in enumerate(zip(path, path[1:])):
                largest = max(abs(a - b) for a, b in zip(start, end))
                count = max(int(math.ceil(largest / step)), 1)
                for i in range(1, count + 1):
                    ratio = i / count
                    state.set_joint_group_positions(
                        self.ARM_GROUP,
                        [a + (b - a) * ratio for a, b in zip(start, end)])
                    state.update()
                    if scene.is_state_colliding(state, self.ARM_GROUP, True):
                        return index
        return None

    def current_joint_values(self):
        """アームの現在の関節角[rad]."""
        with self._robot.get_planning_scene_monitor().read_only() as scene:
            return list(
                scene.current_state.get_joint_group_positions(self.ARM_GROUP))

    def move_to_pose(self, x, y, z, roll, pitch, yaw, velocity_scale=None):
        """位置[m]・姿勢[deg]を指定してEND_EFFECTOR_LINKを合わせる."""
        quat = Rotation.from_euler(
            'xyz', [roll, pitch, yaw], degrees=True).as_quat()
        return self.move_to_pose_quat(x, y, z, quat, velocity_scale)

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

    def move_to_pose_quat(self, x, y, z, quat, velocity_scale=None):
        """位置[m]・クォータニオン(x, y, z, w)を指定してEND_EFFECTOR_LINKを合わせる."""
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = self.GOAL_FRAME
        goal_pose.pose = self._pose_msg(x, y, z, quat)

        self._arm.set_start_state_to_current_state()
        self._arm.set_goal_state(
            pose_stamped_msg=goal_pose, pose_link=self.END_EFFECTOR_LINK)
        return self._plan_and_execute(
            self._arm, self._arm_params,
            f'ポーズ目標 xyz=[{x:+.3f}, {y:+.3f}, {z:+.3f}]', velocity_scale)

    def move_gripper(self, angle_deg, velocity_scale=None):
        """グリッパを角度[deg]を指定して開閉する."""
        robot_state = RobotState(self._robot_model)
        robot_state.set_joint_group_positions(
            self.GRIPPER_GROUP, [math.radians(angle_deg)])
        self._gripper.set_start_state_to_current_state()
        self._gripper.set_goal_state(robot_state=robot_state)
        return self._plan_and_execute(
            self._gripper, self._gripper_params,
            f'グリッパ {angle_deg:.0f}deg', velocity_scale)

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
        # Jazzy の MoveItPy には clear_path_constraints が無いので、空の制約で上書きする
        self._arm.set_path_constraints(Constraints())

    def _plan_and_execute(self, component, params, what, velocity_scale):
        """計画して実行する。結果はモジュール冒頭の文字列で返す."""
        if self.cancel_requested:
            return CANCELED

        scale = self.velocity_scale if velocity_scale is None else velocity_scale
        params.max_velocity_scaling_factor = scale
        params.max_acceleration_scaling_factor = self.acceleration_scale
        plan_result = component.plan(single_plan_parameters=params)
        if not plan_result:
            # 同じ目標で失敗し続けるとログが埋まるので間引く
            self._logger.warn(f'{what}: 計画に失敗',
                              throttle_duration_sec=5.0)
            return PLAN_FAILED
        return self._execute(plan_result.trajectory, what)

    def _execute(self, trajectory, what):
        # 計画は止められないので、計画中に来た取り消しはここで受ける
        if self.cancel_requested:
            self._logger.info(f'{what}: 取り消されたので動かさない')
            return CANCELED

        self._logger.info(f'{what}: 実行')
        status = self._robot.execute(trajectory, controllers=[]).status
        if status == 'SUCCEEDED':
            return SUCCEEDED
        if self.cancel_requested:
            self._logger.info(f'{what}: 取り消して止めた')
            return CANCELED
        self._logger.warn(f'{what}: 実行に失敗 ({status})')
        return FAILED
