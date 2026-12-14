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
CRANE-X7 のアームを動かすスキルを、BT（manipulator_BehaviorTreeController）から呼べるようにする.

follow_marker（タイマーで正対し続ける単体版）のスキル版。follow_marker は変えずに残してあり、
単体で試すときはそちらを使う。動作の中身（正対の判断 viewpoint.py、アームの操作 arm.py、
マーカの TF marker_tf.py）は両方で共有している。

提供するスキル（木からは <RunSkill action_name="..."/> で呼ぶ。goal は空で、設定はパラメータ）:

  follow_marker   … マーカの正面へ正対し、settle_time の間動かずに済んだら成功
  watch_pose      … 待機姿勢（watch_pose）へ移動
  home_pose       … SRDF の名前つき姿勢 home へ移動
  motion_<名前>   … config/motions.yaml の決まった動き（motion_tired、motion_look_around）

全スキルを1つのノードで提供する。アームを動かすスキルは1つずつ実行する
（BT も arm を1つずつにするが、BT の外から直接呼ばれたときのため）。
計画・実行・IK・衝突の確認は move_group に頼む（arm.py の ArmController）。

follow_marker と同時に起動しないこと（どちらも同じアームを動かす）。
"""

import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
from crane_x7_aruco_pick.arm import (
    ArmController, CANCELED, FAILED, PLAN_FAILED, SUCCEEDED)
from crane_x7_aruco_pick.marker_tf import MarkerTracker
from crane_x7_aruco_pick.motions import load_motions, waypoints
from crane_x7_aruco_pick.viewpoint import (
    HOLD, MOVE, NONE, selector_defaults, summarize_none, ViewpointSelector)
from manipulator_bt_py import SkillServer

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformException


class ArmSkillServer(Node):
    """アームのスキルを SkillServer で提供するノード（アームは move_group 経由で動かす）."""

    def __init__(self):
        super().__init__('arm_skill_server')
        self._logger = self.get_logger()
        self._declare_parameters()

        self.watch_pose = list(self.get_parameter('watch_pose').value)
        self.control_period = self.get_parameter('control_period').value
        self.settle_time = self.get_parameter('settle_time').value
        self.lost_timeout = self.get_parameter('lost_timeout').value
        self.no_candidate_timeout = self.get_parameter('no_candidate_timeout').value
        self.timeout = self.get_parameter('timeout').value
        self.motion_intensity = self.get_parameter('motion_intensity').value

        self.selector = ViewpointSelector(**{
            name: self.get_parameter(name).value
            for name in selector_defaults()})
        self.tracker = MarkerTracker(
            self, self.get_parameter('base_frame').value,
            self.get_parameter('marker_frame').value,
            self.get_parameter('max_age').value)

        motions_file = self.get_parameter('motions_file').value or os.path.join(
            get_package_share_directory('crane_x7_aruco_pick'),
            'config', 'motions.yaml')
        self.motions = load_motions(motions_file)

        self.arm = ArmController(
            self._logger,
            moveit_node_name='arm_skill_server_moveit',
            velocity_scale=self.get_parameter('velocity_scale').value,
            acceleration_scale=self.get_parameter('acceleration_scale').value,
            planning_time=self.get_parameter('planning_time').value,
            ik_timeout=self.get_parameter('ik_timeout').value,
        )
        # 視点の座標系。空なら手先（ArmController.END_EFFECTOR_LINK）
        self.view_link = self.get_parameter('view_link').value
        self._view_offset_ready = not self.view_link
        self.arm.set_joint_constraints()

        # アームを動かすスキルは1つずつ。_active は実行中のスキルの名前
        self._lock = threading.Lock()
        self._active = None
        # 1 回の判断で IK を確かめた回数（ログ用）
        self._ik_calls = 0

        skills = {
            'follow_marker': self._follow_marker,
            'watch_pose': lambda context: self.arm.move_to_watch_pose(self.watch_pose),
            'home_pose': lambda context: self.arm.move_to_named_pose('home'),
        }
        for motion_name in self.motions:
            skills[f'motion_{motion_name}'] = (
                lambda context, name=motion_name: self._play_motion(name))
        self._servers = [self._skill(name, body) for name, body in skills.items()]
        self._logger.info(f'スキルを提供中: {", ".join(skills)}')

    def _declare_parameters(self):
        self.declare_parameter('base_frame', 'base_link')
        # follow_marker スキルで正対するマーカの TF フレーム
        self.declare_parameter('marker_frame', 'marker_0')
        # これより古いTFは見えていない扱い [s]
        self.declare_parameter('max_age', 1.0)
        # 正対の判断周期 [s]
        self.declare_parameter('control_period', 0.5)
        # この時間 [s] 動かずに済んだら follow_marker は成功
        self.declare_parameter('settle_time', 1.5)
        # マーカを見失ってからこの時間 [s] で follow_marker は失敗
        self.declare_parameter('lost_timeout', 3.0)
        # どの視点にも動けない状態がこの時間 [s] 続いたら follow_marker は失敗
        self.declare_parameter('no_candidate_timeout', 5.0)
        # follow_marker 全体の制限時間 [s]。0 なら無制限
        self.declare_parameter('timeout', 30.0)
        # 待機姿勢 [deg]。watch_pose スキルと、決まった動きの基準
        self.declare_parameter('watch_pose', list(ArmController.WATCH_POSE_DEG))
        # 空なら share/crane_x7_aruco_pick/config/motions.yaml
        self.declare_parameter('motions_file', '')
        # 決まった動きの大きさ（0〜1）
        self.declare_parameter('motion_intensity', 1.0)
        self.declare_parameter('velocity_scale', 0.2)
        self.declare_parameter('acceleration_scale', 0.2)
        self.declare_parameter('planning_time', 2.0)
        self.declare_parameter('ik_timeout', 0.005)
        # 視点の目標を合わせる座標系。カメラの光学座標系（例: camera_infra1_optical_frame）に
        # すると、マーカがちょうど画像の中心に来る。空なら手先（グリッパの根元。カメラとは
        # 数 cm ずれる）。手先からのずれは、最初の follow_marker のときに TF から読む
        self.declare_parameter('view_link', '')
        # 視点の選び方（意味は follow_marker のパラメータと同じ）
        for name, default in selector_defaults().items():
            self.declare_parameter(name, default)

    # --- 共通の枠 ---

    def _skill(self, name, body):
        """
        body（context -> 結果の文字列）を、アームを専有して実行するスキルにする.

        結果の文字列は arm.py の SUCCEEDED / PLAN_FAILED / CANCELED / FAILED。
        SUCCEEDED なら成功として BT に返す。
        """
        def run(context):
            with self._lock:
                self.arm.clear_cancel()
                self._active = name
                try:
                    if context.canceled():
                        return False
                    context.feedback(name)
                    outcome = body(context)
                    self._logger.info(f'[{name}] 終了: {outcome}')
                    return outcome == SUCCEEDED
                finally:
                    self._active = None
                    self.arm.clear_cancel()

        def stop():
            # 取り消されたスキルが動いているときだけアームを止める
            if self._active == name:
                self.arm.cancel()

        return SkillServer(self, name, run, stop)

    # --- 決まった動き ---

    def _play_motion(self, name):
        # 待機姿勢までは計画して干渉を避け、そこから決まった動きを通る
        outcome = self.arm.move_to_watch_pose(self.watch_pose)
        if outcome != SUCCEEDED:
            return outcome
        motion = self.motions[name]
        return self.arm.follow_joint_path(
            waypoints(motion, self.watch_pose, self.motion_intensity),
            motion.velocity_scale)

    # --- follow_marker ---

    def _follow_marker(self, context):
        """
        マーカの正面へ動き、settle_time の間 hold が続いたら成功する.

        follow_marker.on_timer（タイマーで繰り返す判断）を、終わる条件つきのループにしたもの。
        判断の中身は follow_marker と同じ ViewpointSelector を使う。
        """
        if not self._prepare_view_offset():
            return FAILED
        # 前の呼び出しのあとに別のスキルでアームが動いているかもしれないので、
        # 前回の視点にいる前提を捨てる
        self.selector.reset()

        start = time.monotonic()
        last_seen = start
        hold_since = None
        stuck_since = None

        while True:
            now = time.monotonic()
            if context.canceled() or self.arm.cancel_requested:
                return CANCELED
            if self.timeout > 0.0 and now - start > self.timeout:
                self._logger.warn(f'{self.timeout:.1f}s で正対できなかった')
                return FAILED

            pose = self.tracker.lookup()
            if pose is None:
                hold_since = None
                if now - last_seen > self.lost_timeout:
                    self._logger.warn(f'{self.tracker.marker_frame} を見失った')
                    return FAILED
                time.sleep(self.control_period)
                continue
            last_seen = now

            # 判断にかかる時間は、ほぼ move_group の /compute_ik の呼び出しの合計
            self._ik_calls = 0
            decide_start = time.monotonic()
            decision = self.selector.decide(pose, self._ik_feasible)
            decide_ms = (time.monotonic() - decide_start) * 1000.0
            if decision.kind == HOLD:
                stuck_since = None
                hold_since = hold_since or now
                context.feedback(
                    f'正対中 theta={decision.candidate.theta_deg:.0f}deg')
                if now - hold_since >= self.settle_time:
                    self._logger.info(
                        f'正対した theta={decision.candidate.theta_deg:.0f}deg '
                        f'距離={decision.candidate.distance:.3f}m')
                    return SUCCEEDED
            elif decision.kind == NONE:
                hold_since = None
                stuck_since = stuck_since or now
                self._logger.warn(
                    f'どの視点からも撮れない。{summarize_none(decision)}',
                    throttle_duration_sec=5.0)
                if now - stuck_since > self.no_candidate_timeout:
                    return FAILED
            elif decision.kind == MOVE:
                hold_since = None
                chosen = decision.candidate
                self._logger.info(
                    f'視点を決めた theta={chosen.theta_deg:.0f}deg '
                    f'（判断 {decide_ms:.0f}ms、IK {self._ik_calls}回）')
                context.feedback(f'移動中 theta={chosen.theta_deg:.0f}deg')
                outcome = self.arm.move_to_pose_quat(
                    chosen.position[0], chosen.position[1], chosen.position[2],
                    chosen.rotation.as_quat())
                if outcome == SUCCEEDED:
                    stuck_since = None
                    self.selector.commit(chosen)
                    continue
                if outcome in (CANCELED, FAILED):
                    return outcome
                # PLAN_FAILED: IKは通ったのに経路が取れなかった。次の候補へは落とさず、
                # 動けない状態として待つ
                stuck_since = stuck_since or now
                if now - stuck_since > self.no_candidate_timeout:
                    self._logger.warn(f'theta={chosen.theta_deg:.0f}deg への経路が取れない')
                    return PLAN_FAILED
            time.sleep(self.control_period)

    def _prepare_view_offset(self):
        """
        手先から視点（view_link）へのずれを TF から読み、アームに設定する.

        カメラの光学座標系は URDF に無く（D435 の use_nominal_extrinsics は false）、
        カメラのドライバが TF で出すので、MoveIt のリンクとしては使えない。
        カメラは手先に固定されているので、ずれは 1 回読めばよい。
        """
        if self._view_offset_ready:
            return True
        try:
            tf = self.tracker.tf_buffer.lookup_transform(
                ArmController.END_EFFECTOR_LINK, self.view_link, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=2.0))
        except TransformException as ex:
            self._logger.error(
                f'{ArmController.END_EFFECTOR_LINK} から {self.view_link} への TF が無い'
                f'（カメラのドライバは起動している？）: {ex}')
            return False
        t = tf.transform.translation
        q = tf.transform.rotation
        self.arm.set_view_offset((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        self._view_offset_ready = True
        self._logger.info(
            f'視点 {self.view_link}: 手先から [{t.x:+.4f}, {t.y:+.4f}, {t.z:+.4f}] m')
        return True

    def _ik_feasible(self, position, quat):
        self._ik_calls += 1
        return self.arm.ik_feasible(position[0], position[1], position[2], quat)


def main(args=None):
    rclpy.init(args=args)
    node = ArmSkillServer()
    # 動作中も取り消しを受け付けるため、複数スレッドで回す
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.arm.cancel()
        node.arm.clear_joint_constraints()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
