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
move_group を使った CRANE-X7 のアーム / グリッパ制御.

経路の計画・実行・IK の確認・衝突の確認は、すべて move_group（1 つ）に頼む。
周りの状況（障害物・手に持っている物）と MoveIt の設定を、チームの全スキルで共有するため。

    計画と実行      /move_action（MoveGroup アクション。stamp の MoveGroupInterface と同じ経路）
    決まった動き    /execute_trajectory（計画しない軌道をそのまま実行）
    IK の確認       /compute_ik
    衝突の確認      /check_state_validity
    名前つき姿勢    /robot_description_semantic（SRDF の group_state）

動かすメソッドは結果を次の文字列で返す:
    SUCCEEDED   … 最後まで動いた
    PLAN_FAILED … 計画できなかった（アームは動いていない）
    CANCELED    … cancel() で止めた
    FAILED      … 実行に失敗した（コントローラの異常など）、move_group に届かない

cancel() は別スレッドから呼ぶ。送っているアクションの goal を取り消し、
move_group に実行中の軌道を止めさせる（/trajectory_execution_event に stop。
C++ の MoveGroupInterface::stop() と同じ）。計画中なら、計画が終わった時点で
move_group が実行に進まずに止まる。

/execute_trajectory は goal を取り消しても実行中の軌道を止めない（Jazzy の move_group で
確認した）ので、軌道は stop で止める。
"""

import math
import threading
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from crane_x7_aruco_pick.view_pose import view_to_end_effector
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    BoundingVolume, Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes,
    OrientationConstraint, PlanningOptions, PositionConstraint, RobotTrajectory)
from moveit_msgs.srv import GetPositionIK, GetStateValidity
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

SUCCEEDED = 'succeeded'
PLAN_FAILED = 'plan_failed'
CANCELED = 'canceled'
FAILED = 'failed'

# 計画のあと、実行の段階で失敗したことを表すエラーコード（それ以外の失敗は「計画できなかった」）
_EXECUTION_ERRORS = (
    MoveItErrorCodes.CONTROL_FAILED,
    MoveItErrorCodes.TIMED_OUT,
    MoveItErrorCodes.UNABLE_TO_AQUIRE_SENSOR_DATA,
    MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE,
)


class ArmController:
    """planning group 'arm' / 'gripper' を move_group 経由でまとめて扱うラッパ."""

    ARM_GROUP = 'arm'
    GRIPPER_GROUP = 'gripper'
    # group 'arm' の関節（根元から順。関節角の列はこの順で受け渡す）
    ARM_JOINTS = (
        'crane_x7_shoulder_fixed_part_pan_joint',
        'crane_x7_shoulder_revolute_part_tilt_joint',
        'crane_x7_upper_arm_revolute_part_twist_joint',
        'crane_x7_upper_arm_revolute_part_rotate_joint',
        'crane_x7_lower_arm_fixed_part_joint',
        'crane_x7_lower_arm_revolute_part_joint',
        'crane_x7_wrist_joint',
    )
    # group 'gripper' で動かす関節（もう片方の指は mimic で付いてくる）
    GRIPPER_JOINT = 'crane_x7_gripper_finger_a_joint'

    # 目標ポーズを与える座標系と、その目標に合わせるリンク。
    # 注意: END_EFFECTOR_LINKは指先ではなくグリッパの根元なので、
    # 実際に掴む高さにはおよそ+0.05mのオフセットが必要になる。
    # カメラなど手先に固定された別の座標系で目標を与えたいときは set_view_offset を使う。
    GOAL_FRAME = 'crane_x7_mounting_plate_link'
    END_EFFECTOR_LINK = 'crane_x7_gripper_base_link'

    # 計画器（以前 MoveItPy で使っていた config/moveit_py.yaml の ompl_rrtc と同じ）
    PLANNING_PIPELINE = 'ompl'
    PLANNER_ID = 'RRTConnectkConfigDefault'
    # ポーズ目標の許容誤差（MoveIt の constructGoalConstraints の既定と同じ）[m]・[rad]
    POSITION_TOLERANCE = 1e-3
    ORIENTATION_TOLERANCE = 1e-2
    # 関節角目標の許容誤差 [rad]
    JOINT_TOLERANCE = 1e-3
    # move_group のサーバや関節角が届くまで待つ時間 [s]
    SERVER_TIMEOUT = 10.0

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
        """
        move_group と話すためのノード（moveit_node_name）を作り、専用のスレッドで回す.

        呼び出し側のノードが 1 スレッドで回っていても、ここで待つ間に応答を受け取れる。
        """
        self._logger = logger
        self._ik_timeout = ik_timeout
        self._planning_time = planning_time
        # 呼ぶたびに velocity_scale を省略したときの値
        self.velocity_scale = velocity_scale
        self.acceleration_scale = acceleration_scale
        # ポーズ目標の座標系（視点）の、END_EFFECTOR_LINK から見た位置と回転。
        # None なら視点 = END_EFFECTOR_LINK
        self._view_offset = None
        # set_joint_constraints で設定する、アームの計画にかける関節の制限
        self._path_constraints = Constraints()

        self._node = rclpy.create_node(moveit_node_name)
        group = ReentrantCallbackGroup()
        self._move_client = ActionClient(
            self._node, MoveGroup, '/move_action', callback_group=group)
        self._execute_client = ActionClient(
            self._node, ExecuteTrajectory, '/execute_trajectory', callback_group=group)
        self._ik_client = self._node.create_client(
            GetPositionIK, '/compute_ik', callback_group=group)
        self._validity_client = self._node.create_client(
            GetStateValidity, '/check_state_validity', callback_group=group)

        self._joint_positions = {}
        self._joint_received = threading.Event()
        self._node.create_subscription(
            JointState, '/joint_states', self._on_joint_states, 10, callback_group=group)
        # move_group が SRDF を出し続ける（後から購読しても受け取れる QoS）
        self._srdf = None
        self._srdf_received = threading.Event()
        self._node.create_subscription(
            String, '/robot_description_semantic', self._on_srdf,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=group)

        # move_group の実行中の軌道を止める口（MoveGroupInterface::stop() と同じ）
        self._execution_event = self._node.create_publisher(
            String, '/trajectory_execution_event', 1)

        # 送っているアクションの goal（cancel() で取り消す）
        self._goal_lock = threading.Lock()
        self._goal_handle = None
        self._cancel_requested = threading.Event()

        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        self._logger.info(
            f'move_group を使う (速度{velocity_scale:.2f} '
            f'加速度{acceleration_scale:.2f} 計画時間{planning_time:.1f}s)')

    def _spin(self):
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass

    def _on_joint_states(self, msg):
        for name, position in zip(msg.name, msg.position):
            self._joint_positions[name] = position
        if all(name in self._joint_positions for name in self.ARM_JOINTS):
            self._joint_received.set()

    def _on_srdf(self, msg):
        self._srdf = msg.data
        self._srdf_received.set()

    # --- 取り消し ---

    def cancel(self):
        """
        いまの動作を止める。別スレッドから呼ぶ.

        次に動かすメソッドを呼ぶ前に clear_cancel() で解除すること。
        """
        self._cancel_requested.set()
        with self._goal_lock:
            if self._goal_handle is not None:
                self._cancel_goal(self._goal_handle)
                self._execution_event.publish(String(data='stop'))

    def _cancel_goal(self, handle):
        """送った goal の取り消しを move_group に頼む。断られたらログに出す."""
        def on_response(future):
            response = future.result()
            # 取り消しより先に goal が終わっていた（ERROR_GOAL_TERMINATED）なら問題ない
            if response is not None and (
                    response.goals_canceling
                    or response.return_code == CancelGoal.Response.ERROR_GOAL_TERMINATED):
                return
            self._logger.warn(
                f'move_group が取り消しを受け付けなかった '
                f'(return_code {getattr(response, "return_code", None)})')
        handle.cancel_goal_async().add_done_callback(on_response)

    def clear_cancel(self):
        """cancel() の要求を解除する。新しい動作を始める前に呼ぶ."""
        self._cancel_requested.clear()

    @property
    def cancel_requested(self):
        """cancel() が呼ばれ、まだ clear_cancel() されていないか."""
        return self._cancel_requested.is_set()

    # --- 目標の種類ごとの動かし方 ---

    def move_to_named_pose(self, configuration_name, velocity_scale=None):
        """SRDFに定義された姿勢名（home, vertical）へ動かす."""
        positions = self._named_pose(configuration_name)
        if positions is None:
            self._logger.warn(f'名前付き姿勢 {configuration_name} がSRDFに無い')
            return PLAN_FAILED
        return self._move(
            self.ARM_GROUP, self._joint_goal(positions),
            f'名前付き姿勢 {configuration_name}', velocity_scale)

    def move_to_watch_pose(self, joint_deg=None, velocity_scale=None):
        """カメラで作業領域を見渡す待機姿勢へ動かす。joint_degで差し替え可能."""
        if joint_deg is None:
            joint_deg = self.WATCH_POSE_DEG
        joint_values = [math.radians(deg) for deg in joint_deg]
        return self.move_to_joint_values(joint_values, velocity_scale)

    def move_to_joint_values(self, joint_values, velocity_scale=None):
        """関節角[rad]を直接指定して動かす."""
        return self._move(
            self.ARM_GROUP, self._joint_goal(dict(zip(self.ARM_JOINTS, joint_values))),
            '関節角目標', velocity_scale)

    def move_to_pose(self, x, y, z, roll, pitch, yaw, velocity_scale=None):
        """位置[m]・姿勢[deg]を指定して視点を合わせる."""
        quat = Rotation.from_euler(
            'xyz', [roll, pitch, yaw], degrees=True).as_quat()
        return self.move_to_pose_quat(x, y, z, quat, velocity_scale)

    def move_to_pose_quat(self, x, y, z, quat, velocity_scale=None):
        """位置[m]・クォータニオン(x, y, z, w)を指定して視点を合わせる."""
        x, y, z, quat = self._to_end_effector(x, y, z, quat)
        return self._move(
            self.ARM_GROUP, self._pose_goal(self._pose_stamped(x, y, z, quat)),
            f'ポーズ目標 xyz=[{x:+.3f}, {y:+.3f}, {z:+.3f}]', velocity_scale)

    def move_gripper(self, angle_deg, velocity_scale=None):
        """グリッパを角度[deg]を指定して開閉する."""
        return self._move(
            self.GRIPPER_GROUP,
            self._joint_goal({self.GRIPPER_JOINT: math.radians(angle_deg)}),
            f'グリッパ {angle_deg:.0f}deg', velocity_scale)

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

        previous = self.current_joint_values()
        if previous is None:
            return FAILED
        collision = self._find_collision([previous] + list(waypoints))
        if collision is not None:
            self._logger.warn(
                f'関節角の列: {collision + 1}点目への途中で干渉するので動かさない')
            return PLAN_FAILED

        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = list(self.ARM_JOINTS)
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
            point.time_from_start = self._duration(elapsed)
            trajectory.joint_trajectory.points.append(point)

        what = f'関節角の列 {len(waypoints)}点 ({elapsed:.1f}s)'
        self._logger.info(f'{what}: 実行')
        response = self._send_goal(
            self._execute_client, ExecuteTrajectory.Goal(trajectory=trajectory), what)
        return self._outcome(response, what)

    # --- 確認（動かさない） ---

    def current_joint_values(self):
        """アームの現在の関節角[rad]。/joint_states が届かなければ None."""
        if not self._joint_received.wait(self.SERVER_TIMEOUT):
            self._logger.error('/joint_states にアームの関節角が届かない')
            return None
        return [self._joint_positions[name] for name in self.ARM_JOINTS]

    def ik_feasible(self, x, y, z, quat):
        """
        その手先位置姿勢に逆運動学の解があるかを返す.

        計画は投げない（move_group の /compute_ik を呼ぶだけ）。候補を絞ってから
        計画したいときに使う。解があっても経路が取れるとは限らない点に注意。
        """
        x, y, z, quat = self._to_end_effector(x, y, z, quat)
        request = GetPositionIK.Request()
        request.ik_request.group_name = self.ARM_GROUP
        request.ik_request.ik_link_name = self.END_EFFECTOR_LINK
        request.ik_request.pose_stamped = self._pose_stamped(x, y, z, quat)
        request.ik_request.timeout = self._duration(self._ik_timeout)
        # 以前の MoveItPy（RobotState.set_from_ik）と同じく、衝突は見ずに解の有無だけを見る。
        # 初期値は move_group の今の姿勢
        request.ik_request.avoid_collisions = False
        request.ik_request.robot_state.is_diff = True
        response = self._call(self._ik_client, request)
        return response is not None and response.error_code.val == MoveItErrorCodes.SUCCESS

    def _find_collision(self, path):
        """
        関節角の列を直線補間でたどり、干渉する区間の番号を返す（無ければNone）.

        補間の刻みは COLLISION_CHECK_STEP_DEG。グリッパなどアーム以外の関節は
        move_group が知っている今の値のまま調べる。
        """
        step = math.radians(self.COLLISION_CHECK_STEP_DEG)
        request = GetStateValidity.Request()
        request.group_name = self.ARM_GROUP
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = list(self.ARM_JOINTS)

        checked = 0
        start_time = time.monotonic()
        try:
            for index, (start, end) in enumerate(zip(path, path[1:])):
                largest = max(abs(a - b) for a, b in zip(start, end))
                count = max(int(math.ceil(largest / step)), 1)
                for i in range(1, count + 1):
                    ratio = i / count
                    request.robot_state.joint_state.position = [
                        float(a + (b - a) * ratio) for a, b in zip(start, end)]
                    response = self._call(self._validity_client, request)
                    checked += 1
                    if response is None or not response.valid:
                        return index
            return None
        finally:
            elapsed = time.monotonic() - start_time
            self._logger.info(
                f'干渉の確認: {checked}姿勢 {elapsed * 1000:.0f}ms '
                f'（1姿勢 {elapsed * 1000 / max(checked, 1):.1f}ms）')

    # --- 視点 ---

    def set_view_offset(self, translation, quat):
        """
        ポーズ目標を、END_EFFECTOR_LINK ではなく手先に固定された別の座標系（視点）で与える.

        translation と quat (x, y, z, w) は、END_EFFECTOR_LINK から見た視点の位置と回転。
        カメラの光学座標系を視点にすると、look_at の目標がそのまま画像の中心に来る。
        """
        self._view_offset = (np.asarray(translation, dtype=float),
                             Rotation.from_quat(quat))

    def _to_end_effector(self, x, y, z, quat):
        """視点の目標を END_EFFECTOR_LINK の目標に直す."""
        if self._view_offset is None:
            return x, y, z, quat
        position, rotation = view_to_end_effector(
            (x, y, z), Rotation.from_quat(quat), *self._view_offset)
        return position[0], position[1], position[2], rotation.as_quat()

    # --- 関節の制限 ---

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

        # アームの計画のリクエストに毎回入れる（move_group 側には残らない）
        self._path_constraints = constraints
        self._logger.info('関節可動制限を設定')

    def clear_joint_constraints(self):
        """設定した関節可動制限を解除する."""
        self._path_constraints = Constraints()

    # --- move_group とのやりとり ---

    def _move(self, group_name, goal_constraints, what, velocity_scale):
        """move_group の /move_action で計画して実行する。結果はモジュール冒頭の文字列で返す."""
        scale = self.velocity_scale if velocity_scale is None else velocity_scale
        request = MotionPlanRequest()
        request.group_name = group_name
        request.pipeline_id = self.PLANNING_PIPELINE
        request.planner_id = self.PLANNER_ID
        request.num_planning_attempts = 1
        request.allowed_planning_time = float(self._planning_time)
        request.max_velocity_scaling_factor = float(scale)
        request.max_acceleration_scaling_factor = float(self.acceleration_scale)
        request.goal_constraints = [goal_constraints]
        if group_name == self.ARM_GROUP:
            request.path_constraints = self._path_constraints
        # 始点は move_group が知っている今の姿勢
        request.start_state.is_diff = True
        # MoveGroupInterface の既定と同じ作業空間（関節空間の計画では使われない）
        request.workspace_parameters.header.frame_id = self.GOAL_FRAME
        request.workspace_parameters.min_corner.x = -1.0
        request.workspace_parameters.min_corner.y = -1.0
        request.workspace_parameters.min_corner.z = -1.0
        request.workspace_parameters.max_corner.x = 1.0
        request.workspace_parameters.max_corner.y = 1.0
        request.workspace_parameters.max_corner.z = 1.0

        options = PlanningOptions()
        options.plan_only = False
        options.planning_scene_diff.is_diff = True
        options.planning_scene_diff.robot_state.is_diff = True

        self._logger.info(f'{what}: 計画・実行')
        response = self._send_goal(
            self._move_client, MoveGroup.Goal(request=request, planning_options=options), what)
        return self._outcome(response, what)

    def _send_goal(self, client, goal, what):
        """
        アクションの goal を送り、結果（GetResult の応答）を待って返す.

        送る前と受理された直後に取り消しを確かめるので、goal を送る途中に
        cancel() が来ても取りこぼさない。送れなければ None。
        """
        if not client.wait_for_server(timeout_sec=self.SERVER_TIMEOUT):
            self._logger.error(f'{what}: move_group のアクションに届かない（move_group は起動している？）')
            return None
        with self._goal_lock:
            if self.cancel_requested:
                return CANCELED
            send_future = client.send_goal_async(goal)
        handle = self._wait(send_future, self.SERVER_TIMEOUT)
        if handle is None or not handle.accepted:
            self._logger.error(f'{what}: move_group が goal を受け付けない')
            return None
        with self._goal_lock:
            self._goal_handle = handle
            if self.cancel_requested:
                self._cancel_goal(handle)
        try:
            return self._wait(handle.get_result_async(), None)
        finally:
            with self._goal_lock:
                self._goal_handle = None

    def _outcome(self, response, what):
        """アクションの結果を SUCCEEDED / PLAN_FAILED / CANCELED / FAILED に直す."""
        if response == CANCELED:
            self._logger.info(f'{what}: 取り消されたので動かさない')
            return CANCELED
        if response is None:
            return FAILED
        code = response.result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            return SUCCEEDED
        if response.status == GoalStatus.STATUS_CANCELED or self.cancel_requested:
            self._logger.info(f'{what}: 取り消して止めた')
            return CANCELED
        if code in _EXECUTION_ERRORS:
            self._logger.warn(f'{what}: 実行に失敗 (error_code {code})')
            return FAILED
        # 同じ目標で失敗し続けるとログが埋まるので間引く
        self._logger.warn(f'{what}: 計画に失敗 (error_code {code})',
                          throttle_duration_sec=5.0)
        return PLAN_FAILED

    def _call(self, client, request):
        """サービスを呼んで応答を待つ。届かなければ None."""
        if not client.wait_for_service(timeout_sec=self.SERVER_TIMEOUT):
            self._logger.error(
                f'{client.srv_name} に届かない（move_group は起動している？）',
                throttle_duration_sec=5.0)
            return None
        return self._wait(client.call_async(request), self.SERVER_TIMEOUT)

    @staticmethod
    def _wait(future, timeout):
        """専用のスレッドが受け取るのを待つ。時間切れなら None."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return None
        return future.result()

    def _named_pose(self, name):
        """SRDF の group_state（group 'arm'）から関節角を読む。無ければ None."""
        if not self._srdf_received.wait(self.SERVER_TIMEOUT):
            self._logger.error('/robot_description_semantic が届かない（move_group は起動している？）')
            return None
        for state in ET.fromstring(self._srdf).iter('group_state'):
            if state.get('name') == name and state.get('group') == self.ARM_GROUP:
                return {joint.get('name'): float(joint.get('value'))
                        for joint in state.iter('joint')}
        return None

    def _joint_goal(self, positions):
        """関節名 → 角度[rad] の目標を作る."""
        constraints = Constraints()
        for name, position in positions.items():
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = name
            joint_constraint.position = float(position)
            joint_constraint.tolerance_above = self.JOINT_TOLERANCE
            joint_constraint.tolerance_below = self.JOINT_TOLERANCE
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)
        return constraints

    def _pose_goal(self, pose_stamped):
        """END_EFFECTOR_LINK をその位置姿勢に合わせる目標を作る."""
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [self.POSITION_TOLERANCE]
        position = PositionConstraint()
        position.header = pose_stamped.header
        position.link_name = self.END_EFFECTOR_LINK
        position.constraint_region = BoundingVolume(
            primitives=[sphere], primitive_poses=[pose_stamped.pose])
        position.weight = 1.0

        orientation = OrientationConstraint()
        orientation.header = pose_stamped.header
        orientation.link_name = self.END_EFFECTOR_LINK
        orientation.orientation = pose_stamped.pose.orientation
        orientation.absolute_x_axis_tolerance = self.ORIENTATION_TOLERANCE
        orientation.absolute_y_axis_tolerance = self.ORIENTATION_TOLERANCE
        orientation.absolute_z_axis_tolerance = self.ORIENTATION_TOLERANCE
        orientation.weight = 1.0

        return Constraints(
            position_constraints=[position], orientation_constraints=[orientation])

    def _pose_stamped(self, x, y, z, quat):
        """GOAL_FRAME の位置[m]とクォータニオン(x, y, z, w)から PoseStamped を作る."""
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = self.GOAL_FRAME
        pose_stamped.pose = self._pose_msg(x, y, z, quat)
        return pose_stamped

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

    @staticmethod
    def _duration(seconds):
        """秒を builtin_interfaces/Duration にする."""
        return Duration(sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9))
