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

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation


class FollowMarker(Node):
    """
    マーカが動いたら、その正面のホバー位置へ計画・実行を繰り返す.

    「正面」はマーカの法線方向（マーカ座標系のz軸）なので、
    床に置いたマーカなら真上、壁に貼ったマーカなら水平方向の手前になる。
    手先はマーカの表面を向く。

    連続的なビジュアルサーボではなく「停止 → 計画 → 実行」の繰り返し。
    マーカが move_threshold / rotate_threshold 以上動いたときだけ
    再計画するので、検出ノイズでアームが細かく震えることがない。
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
        )
        self.arm.set_joint_constraints()

        # 直前に指令したホバー目標 (位置, 姿勢)。再計画の判定に使う
        self._last_goal = None
        # 計画・実行中の再入防止
        self._busy = False

        self._move_to_start_pose()

        if self.dry_run:
            self._logger.warn(
                '=== DRY RUN ===  目標座標をログに出すだけで追従しません。'
                '実際に動かすときは dry_run:=false を指定してください。')

        period = self.get_parameter('control_period').value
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

        position, rotation = self._hover_goal(pose)

        reason = self._reject_reason(position)
        if reason is not None:
            self._logger.warn(
                f'目標を棄却 {self._format_goal(position, rotation)}: '
                f'{reason}', throttle_duration_sec=2.0)
            return

        if self._last_goal is not None:
            last_position, last_rotation = self._last_goal
            moved = np.linalg.norm(position - last_position)
            rotated = math.degrees(
                (last_rotation.inv() * rotation).magnitude())
            if moved < self.move_threshold and rotated < self.rotate_threshold:
                self._logger.debug(
                    f'変化量 {moved * 1000:.0f}mm / {rotated:.1f}deg が'
                    '閾値未満のため維持')
                return

        if self.dry_run:
            self._logger.info(
                f'[DRY RUN] 目標 {self._format_goal(position, rotation)} '
                f'age={pose.age:.2f}s')
            self._last_goal = (position, rotation)
            return

        self._busy = True
        try:
            moved_ok = self.arm.move_to_pose_quat(
                position[0], position[1], position[2], rotation.as_quat())
            if moved_ok:
                self._last_goal = (position, rotation)
        finally:
            self._busy = False

    def _hover_goal(self, pose):
        """マーカ表面から法線方向にhover_offset離れ、マーカを向く手先目標を返す."""
        marker_rotation = Rotation.from_quat(pose.quat)

        # ArUcoのマーカ座標系はz軸が表面から手前（カメラ側）へ向く。
        # マーカ座標系で (0, 0, hover_offset) の点をbase_frame座標系に直す
        position = np.array([pose.x, pose.y, pose.z]) + marker_rotation.apply(
            [0.0, 0.0, self.hover_offset])

        # x軸まわりに180度回すと手先のz軸（アプローチ方向）がマーカへ向く。
        # 続けて、その手先のz軸まわりにapproach_yawだけ回す
        rotation = marker_rotation * Rotation.from_euler(
            'XZ', [180.0, self.approach_yaw], degrees=True)
        return position, rotation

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
