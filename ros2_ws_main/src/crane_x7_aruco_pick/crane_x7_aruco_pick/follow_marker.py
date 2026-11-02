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

"""ArUcoマーカの正面に手先を追従させるノード."""

import math

from crane_x7_aruco_pick.arm import ArmController
from crane_x7_aruco_pick.marker_tf import MarkerTracker
from crane_x7_aruco_pick.view_pose import candidates, COST_MODES

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation


class FollowMarker(Node):
    """
    マーカが動いたら、その正面のホバー位置へ計画・実行を繰り返す.

    理想は「法線上、hover_offset離れた点から正対する」こと。そこに解が
    無いときは、法線からのずれ角thetaと距離の差が小さい順に候補を試す。
    どの候補でもカメラはマーカを向くので、マーカは常に画像の中心に残る。

    候補の絞り込みはIK単体で行い、通った1つにだけ計画を投げる。計画は
    1回2秒かかるがIKは5msなので、候補を増やしても遅くならない。

    連続的なビジュアルサーボではなく「停止 → 計画 → 実行」の繰り返し。
    目標が move_threshold / rotate_threshold 以上変わったときだけ
    再計画するので、検出ノイズでアームが細かく震えることがない。

    加えて、いま使っている視点がまだ使えるならそれを持ち続ける。IKの
    可解判定は境界付近でぶれるので、これが無いとマーカが止まっていても
    thetaが往復してアームが動き続ける（theta 5degは hover_offset 0.25m
    で目標位置が0.022m動き、move_thresholdを超えてしまう）。
    """

    def __init__(self):
        super().__init__('follow_marker')
        self._logger = self.get_logger()

        self._declare_parameters()

        self.dry_run = self.get_parameter('dry_run').value
        self.hover_offset = self.get_parameter('hover_offset').value
        self.move_threshold = self.get_parameter('move_threshold').value
        self.rotate_threshold = self.get_parameter('rotate_threshold').value
        self.approach_yaw = self.get_parameter('approach_yaw').value
        self.max_tilt_deg = self.get_parameter('max_tilt_deg').value
        self.tilt_step_deg = self.get_parameter('tilt_step_deg').value
        self.distance_tolerance = self.get_parameter(
            'distance_tolerance').value
        self.distance_step = self.get_parameter('distance_step').value
        self.cost_mode = self.get_parameter('cost_mode').value
        self.distance_cost_per_m = self.get_parameter(
            'distance_cost_per_m').value

        if self.cost_mode not in COST_MODES:
            raise ValueError(
                f'未知の cost_mode: {self.cost_mode}。'
                f'使えるのは {", ".join(COST_MODES)}')
        self.watch_pose = list(self.get_parameter('watch_pose').value)
        self.min_radius = self.get_parameter('min_radius').value
        self.max_radius = self.get_parameter('max_radius').value
        self.min_z = self.get_parameter('min_z').value
        self.max_z = self.get_parameter('max_z').value

        self.tracker = MarkerTracker(
            self,
            self.get_parameter('base_frame').value,
            self.get_parameter('marker_frame').value,
            self.get_parameter('max_age').value,
        )

        self.arm = ArmController(
            self._logger,
            moveit_node_name='follow_marker_moveit',
            velocity_scale=self.get_parameter('velocity_scale').value,
            acceleration_scale=self.get_parameter('acceleration_scale').value,
            planning_time=self.get_parameter('planning_time').value,
            ik_timeout=self.get_parameter('ik_timeout').value,
        )
        self.arm.set_joint_constraints()

        # 直前に指令したホバー目標 (位置, 姿勢)。再計画の判定に使う
        self._last_goal = None
        # 計画・実行中の再入防止
        self._busy = False
        # いま使っている視点 (theta[deg], 距離[m])。保持の判定に使う
        self._last_choice = None

        self._move_to_start_pose()

        if self.dry_run:
            self._logger.warn(
                '=== DRY RUN ===  目標座標をログに出すだけで追従しません。'
                '実際に動かすときは dry_run:=false を指定してください。')

        self.control_period = self.get_parameter('control_period').value
        period = self.control_period
        self.timer = self.create_timer(period, self.on_timer)
        self._logger.info(f'追従開始 (判定周期 {period:.1f}s)')

    def _declare_parameters(self):
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('marker_frame', 'marker_0')
        # これより古いTFは使わない [s]。マーカを見失ったら動かないようにする
        self.declare_parameter('max_age', 1.0)
        # 追従判定の周期 [s]
        self.declare_parameter('control_period', 1.0)
        # マーカ表面から法線方向に離す距離 [m]。近すぎるとマーカが画角から外れる
        self.declare_parameter('hover_offset', 0.25)
        # 目標がこの距離 [m] / 角度 [deg] 以上変わったときだけ再計画する
        self.declare_parameter('move_threshold', 0.02)
        self.declare_parameter('rotate_threshold', 10.0)
        # 手先をアプローチ軸まわりに回す量 [deg]（マーカのx軸基準）。
        # 床のマーカが base_link と同じ向きのとき、旧 approach_rpy
        # [-180, 0, 90] と同じ手先姿勢になる値を既定にしている
        self.declare_parameter('approach_yaw', -90.0)
        # 理想（法線上・正対）からどこまで譲るか。
        # thetaは法線から鉛直へ向かう弧の上だけを探す
        self.declare_parameter('max_tilt_deg', 40.0)
        self.declare_parameter('tilt_step_deg', 5.0)
        # 距離を譲る幅 [m]。0なら距離は動かさない
        self.declare_parameter('distance_tolerance', 0.0)
        self.declare_parameter('distance_step', 0.02)
        # 譲り方の優先順。weighted / angle_first / distance_first
        self.declare_parameter('cost_mode', 'weighted')
        # weightedのときの交換レート [deg/m]。100なら1cm譲る≒1deg譲る
        self.declare_parameter('distance_cost_per_m', 100.0)
        # IK1回あたりの制限時間 [s]。候補の絞り込みに使う
        self.declare_parameter('ik_timeout', 0.005)
        # 追従開始前の待機姿勢 [deg]。壁のマーカを見るときは差し替える
        self.declare_parameter(
            'watch_pose', list(ArmController.WATCH_POSE_DEG))
        # 作業領域の制限。範囲外の目標は棄却する
        self.declare_parameter('min_radius', 0.15)
        self.declare_parameter('max_radius', 0.45)
        # min_zは机に突っ込まないための下限
        self.declare_parameter('min_z', 0.10)
        self.declare_parameter('max_z', 0.45)
        self.declare_parameter('velocity_scale', 0.2)
        self.declare_parameter('acceleration_scale', 0.2)
        self.declare_parameter('planning_time', 2.0)
        # trueのあいだは計画・実行を行わず、目標座標のログ出力だけ行う
        self.declare_parameter('dry_run', True)

    def _move_to_start_pose(self):
        """
        home経由でカメラが作業領域を見渡す待機姿勢へ移動する.

        dry_runでもここだけは動く。カメラがマーカを見られないと
        追従の判定そのものが始まらないため。
        """
        self._logger.info('home姿勢へ移動')
        self.arm.move_to_named_pose('home')
        self._logger.info('待機姿勢へ移動')
        self.arm.move_to_watch_pose(self.watch_pose)

    def on_timer(self):
        if self._busy:
            return

        pose = self.tracker.lookup()
        if pose is None:
            # 取得できない理由はMarkerTracker側がログに出している
            return

        found = self._candidates(pose)
        if self._holding(found):
            self._logger.debug('いまの視点のままでよい')
            return

        chosen, rejected = self._choose(found)
        if chosen is None:
            self._warn_no_candidate(found, rejected)
            return

        if self._is_unchanged(chosen.position, chosen.rotation,
                              self._last_goal):
            self._logger.debug('変化量が閾値未満のため維持')
            return

        if self.dry_run:
            self._logger.info(
                f'[DRY RUN] 目標 '
                f'{self._format_goal(chosen.position, chosen.rotation)} '
                f'theta={chosen.theta_deg:.0f}deg '
                f'd={chosen.distance:.3f}m age={pose.age:.2f}s')
            self._last_goal = (chosen.position, chosen.rotation)
            self._last_choice = (chosen.theta_deg, chosen.distance)
            return

        self._busy = True
        try:
            if self.arm.move_to_pose_quat(
                    chosen.position[0], chosen.position[1],
                    chosen.position[2], chosen.rotation.as_quat()):
                self._last_goal = (chosen.position, chosen.rotation)
                self._last_choice = (chosen.theta_deg, chosen.distance)
                self._logger.info(
                    f'正対から{chosen.theta_deg:.0f}deg譲って追従 '
                    f'(距離 {chosen.distance:.3f}m)')
            else:
                # IKは通ったのに経路が取れなかった。次の候補へは落とさない
                self._logger.warn(
                    'IKの解はあったが経路を取れなかったので待機する'
                    f'（theta={chosen.theta_deg:.0f}deg）。'
                    '周囲の干渉か開始姿勢を確認すること',
                    throttle_duration_sec=5.0)
        finally:
            self._busy = False

    def _candidates(self, pose):
        """マーカ姿勢から視点候補を、理想から譲る量が小さい順に作る."""
        marker_rotation = Rotation.from_quat(pose.quat)
        return candidates(
            np.array([pose.x, pose.y, pose.z]),
            marker_rotation.apply([0.0, 0.0, 1.0]),
            self.hover_offset,
            marker_rotation.apply([1.0, 0.0, 0.0]),
            max_tilt_deg=self.max_tilt_deg,
            tilt_step_deg=self.tilt_step_deg,
            distance_tolerance=self.distance_tolerance,
            distance_step=self.distance_step,
            cost_mode=self.cost_mode,
            distance_cost_per_m=self.distance_cost_per_m,
            roll_deg=self.approach_yaw,
        )

    def _holding(self, found):
        """
        いま使っている視点のままでよいかを返す.

        前回と同じthetaと距離の候補を探し、その目標が閾値未満の変化なら
        持ち続ける。IKは叩かないので、マーカが静止している間は負荷ゼロ。
        """
        if self._last_choice is None or self._last_goal is None:
            return False

        last_theta, last_distance = self._last_choice
        for candidate in found:
            if (math.isclose(candidate.theta_deg, last_theta, abs_tol=1e-6)
                    and math.isclose(candidate.distance, last_distance,
                                     abs_tol=1e-9)):
                return self._is_unchanged(candidate.position,
                                          candidate.rotation,
                                          self._last_goal)
        return False

    def _choose(self, found):
        """
        作業領域に入っていてIKの解がある最初の候補を返す.

        (候補またはNone, 棄却理由の一覧) を返す。IKは1回5ms程度なので、
        候補を全部叩いても計画1回より十分に速い。
        """
        rejected = []
        for candidate in found:
            reason = self._reject_reason(candidate.position)
            if reason is not None:
                rejected.append(f'theta={candidate.theta_deg:.0f}deg: {reason}')
                continue
            if self.arm.ik_feasible(
                    candidate.position[0], candidate.position[1],
                    candidate.position[2], candidate.rotation.as_quat()):
                return candidate, rejected
            rejected.append(
                f'theta={candidate.theta_deg:.0f}deg '
                f'd={candidate.distance:.3f}m: IKの解なし')
        return None, rejected

    def _warn_no_candidate(self, found, rejected):
        """どの候補も使えなかった理由をまとめて報告する."""
        no_ik = sum(1 for reason in rejected if 'IKの解なし' in reason)
        self._logger.warn(
            f'どの視点からも撮れないので待機する。'
            f'候補{len(found)}個すべて不可'
            f'（IKの解なし {no_ik}個 / 作業領域外 {len(rejected) - no_ik}個）。'
            f'先頭の理由: {rejected[0] if rejected else "なし"}',
            throttle_duration_sec=5.0)

    def _is_unchanged(self, position, rotation, reference):
        """referenceの目標と比べて位置・姿勢とも閾値未満の変化かを返す."""
        if reference is None:
            return False
        ref_position, ref_rotation = reference
        moved = np.linalg.norm(position - ref_position)
        rotated = math.degrees((ref_rotation.inv() * rotation).magnitude())
        return moved < self.move_threshold and rotated < self.rotate_threshold

    def _reject_reason(self, position):
        """目標が作業領域外ならその理由を、問題なければNoneを返す."""
        x, y, z = position
        radius = math.hypot(x, y)
        if radius < self.min_radius:
            return f'原点に近すぎる (r={radius:.3f} < {self.min_radius:.3f})'
        if radius > self.max_radius:
            return f'遠すぎる (r={radius:.3f} > {self.max_radius:.3f})'
        if z < self.min_z:
            return f'低すぎる (z={z:.3f} < {self.min_z:.3f})'
        if z > self.max_z:
            return f'高すぎる (z={z:.3f} > {self.max_z:.3f})'
        return None

    @staticmethod
    def _format_goal(position, rotation):
        rpy = rotation.as_euler('xyz', degrees=True)
        return (
            f'xyz=[{position[0]:+.3f}, {position[1]:+.3f}, '
            f'{position[2]:+.3f}] '
            f'rpy=[{rpy[0]:+6.1f}, {rpy[1]:+6.1f}, {rpy[2]:+6.1f}]')


def main(args=None):
    rclpy.init(args=args)

    node = FollowMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.arm.clear_joint_constraints()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
