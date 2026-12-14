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

from crane_x7_aruco_pick.arm import ArmController, SUCCEEDED
from crane_x7_aruco_pick.marker_tf import MarkerTracker
from crane_x7_aruco_pick.viewpoint import (
    HOLD, NONE, selector_defaults, summarize_none, ViewpointSelector)

import rclpy
from rclpy.node import Node


class FollowMarker(Node):
    """
    マーカが動いたら、その正面のホバー位置へ計画・実行を繰り返す.

    単体で追従を確かめるためのノード。BTから使うときは arm_skill_server の
    align_to_target を使う。どちらも MoveItPy を持つので同時に起動しないこと。
    どの視点へ動くかの判断は viewpoint.ViewpointSelector が行う。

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
        self.watch_pose = list(self.get_parameter('watch_pose').value)
        self.selector = ViewpointSelector(**{
            name: self.get_parameter(name).value
            for name in selector_defaults()})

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

        # 計画・実行中の再入防止
        self._busy = False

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

        decision = self.selector.decide(pose, self._ik_feasible)
        if decision.kind == HOLD:
            self._logger.debug('いまの視点のままでよい')
            return
        if decision.kind == NONE:
            self._logger.warn(
                f'どの視点からも撮れないので待機する。{summarize_none(decision)}',
                throttle_duration_sec=5.0)
            return

        chosen = decision.candidate
        if self.dry_run:
            self._logger.info(
                f'[DRY RUN] 目標 '
                f'{self._format_goal(chosen.position, chosen.rotation)} '
                f'theta={chosen.theta_deg:.0f}deg '
                f'd={chosen.distance:.3f}m age={pose.age:.2f}s')
            self.selector.commit(chosen)
            return

        self._busy = True
        try:
            result = self.arm.move_to_pose_quat(
                chosen.position[0], chosen.position[1],
                chosen.position[2], chosen.rotation.as_quat())
            if result == SUCCEEDED:
                self.selector.commit(chosen)
                self._logger.info(
                    f'正対から{chosen.theta_deg:.0f}deg譲って追従 '
                    f'(距離 {chosen.distance:.3f}m)')
            else:
                # IKは通ったのに動けなかった。次の候補へは落とさない
                self._logger.warn(
                    f'IKの解はあったが動けなかったので待機する ({result})'
                    f'（theta={chosen.theta_deg:.0f}deg）。'
                    '周囲の干渉か開始姿勢を確認すること',
                    throttle_duration_sec=5.0)
        finally:
            self._busy = False

    def _ik_feasible(self, position, quat):
        return self.arm.ik_feasible(position[0], position[1], position[2], quat)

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
