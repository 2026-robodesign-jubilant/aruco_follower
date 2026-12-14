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
マーカの姿勢から、どの視点へ動くか（動かないか）を決める.

ROSにもMoveItにも依存しない。IKの可否は decide() の引数で受け取るので、
偽物の関数を渡せば実機無しで判断を確かめられる（view_pose.py と同じ方針）。

使い方:

    selector = ViewpointSelector(hover_offset=0.25)
    decision = selector.decide(pose, ik_feasible)
    if decision.kind == MOVE and arm.move_to(decision.candidate):
        selector.commit(decision.candidate)   # 動き終えたときだけ

アームを別の動作で動かしたら reset() を呼ぶ。前回の視点にいる前提で
hold を返してしまうため。
"""

from collections import namedtuple
import inspect
import math

from crane_x7_aruco_pick.view_pose import candidates, COST_MODES

import numpy as np

from scipy.spatial.transform import Rotation

# いまの視点のままでよい
HOLD = 'hold'
# decision.candidate へ動く
MOVE = 'move'
# どの候補も作業領域外かIKの解なし
NONE = 'none'

Decision = namedtuple('Decision', ['kind', 'candidate', 'found', 'rejected'])
Decision.__doc__ = """
decide() の結果.

kind      : HOLD / MOVE / NONE
candidate : HOLD なら持ち続ける視点、MOVE なら動く先、NONE なら None
found     : 作った候補すべて（理想から譲る量が小さい順）
rejected  : 使えなかった候補の理由。NONE のときのログに使う
"""


class ViewpointSelector:
    """
    理想の視点（法線上・hover_offset 離れて正対）から譲る量が小さい順に試す.

    いま使っている視点がまだ使えるなら、それを持ち続ける。IKの可解判定は
    境界付近でぶれるので、これが無いとマーカが止まっていてもthetaが往復して
    アームが動き続ける（theta 5degは hover_offset 0.25m で目標位置が0.022m
    動き、move_threshold を超えてしまう）。
    """

    def __init__(self, hover_offset=0.25, move_threshold=0.02,
                 rotate_threshold=10.0, approach_yaw=-90.0,
                 max_tilt_deg=40.0, tilt_step_deg=5.0,
                 distance_tolerance=0.0, distance_step=0.02,
                 cost_mode='weighted', distance_cost_per_m=100.0,
                 min_radius=0.15, max_radius=0.45, min_z=0.10, max_z=0.45):
        if cost_mode not in COST_MODES:
            raise ValueError(
                f'未知の cost_mode: {cost_mode}。'
                f'使えるのは {", ".join(COST_MODES)}')
        self.hover_offset = hover_offset
        self.move_threshold = move_threshold
        self.rotate_threshold = rotate_threshold
        self.approach_yaw = approach_yaw
        self.max_tilt_deg = max_tilt_deg
        self.tilt_step_deg = tilt_step_deg
        self.distance_tolerance = distance_tolerance
        self.distance_step = distance_step
        self.cost_mode = cost_mode
        self.distance_cost_per_m = distance_cost_per_m
        self.min_radius = min_radius
        self.max_radius = max_radius
        self.min_z = min_z
        self.max_z = max_z

        # 最後に動き終えた目標 (位置, 姿勢) と、そのときの (theta[deg], 距離[m])
        self._last_goal = None
        self._last_choice = None

    def reset(self):
        """前回の視点を忘れる。アームを別の動作で動かしたあとに呼ぶ."""
        self._last_goal = None
        self._last_choice = None

    def commit(self, candidate):
        """動き終えた視点 candidate を記録する。途中で止まったときは呼ばない."""
        self._last_goal = (candidate.position, candidate.rotation)
        self._last_choice = (candidate.theta_deg, candidate.distance)

    def decide(self, pose, ik_feasible):
        """
        マーカの姿勢から次の行動を決める.

        pose        : x, y, z, quat を持つマーカ姿勢（marker_tf.MarkerPose）
        ik_feasible : (position, quat) -> bool。quat は (x, y, z, w)
        """
        found = self.candidates(pose)

        held = self._holding(found)
        if held is not None:
            return Decision(HOLD, held, found, [])

        chosen, rejected = self._choose(found, ik_feasible)
        if chosen is None:
            return Decision(NONE, None, found, rejected)

        # 選び直した視点が前回とほぼ同じなら動かない（検出ノイズで震えないように）
        if self._is_unchanged(chosen.position, chosen.rotation,
                              self._last_goal):
            return Decision(HOLD, chosen, found, rejected)
        return Decision(MOVE, chosen, found, rejected)

    def candidates(self, pose):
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
        いま使っている視点がまだ使えるなら、その候補を返す.

        前回と同じthetaと距離の候補を探し、その目標が閾値未満の変化なら
        持ち続ける。IKは叩かないので、マーカが静止している間は負荷ゼロ。
        """
        if self._last_choice is None or self._last_goal is None:
            return None

        last_theta, last_distance = self._last_choice
        for candidate in found:
            if (math.isclose(candidate.theta_deg, last_theta, abs_tol=1e-6)
                    and math.isclose(candidate.distance, last_distance,
                                     abs_tol=1e-9)):
                if self._is_unchanged(candidate.position, candidate.rotation,
                                      self._last_goal):
                    return candidate
                return None
        return None

    def _choose(self, found, ik_feasible):
        """
        作業領域に入っていてIKの解がある最初の候補を返す.

        (候補またはNone, 棄却理由の一覧) を返す。IKは1回5ms程度なので、
        候補を全部叩いても計画1回より十分に速い。
        """
        rejected = []
        for candidate in found:
            reason = self.reject_reason(candidate.position)
            if reason is not None:
                rejected.append(f'theta={candidate.theta_deg:.0f}deg: {reason}')
                continue
            if ik_feasible(candidate.position, candidate.rotation.as_quat()):
                return candidate, rejected
            rejected.append(
                f'theta={candidate.theta_deg:.0f}deg '
                f'd={candidate.distance:.3f}m: IKの解なし')
        return None, rejected

    def _is_unchanged(self, position, rotation, reference):
        """referenceの目標と比べて位置・姿勢とも閾値未満の変化かを返す."""
        if reference is None:
            return False
        ref_position, ref_rotation = reference
        moved = np.linalg.norm(position - ref_position)
        rotated = math.degrees((ref_rotation.inv() * rotation).magnitude())
        return moved < self.move_threshold and rotated < self.rotate_threshold

    def reject_reason(self, position):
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


def selector_defaults():
    """引数名と既定値（ViewpointSelector の）。ノードのパラメータ宣言に使う."""
    signature = inspect.signature(ViewpointSelector.__init__)
    return {name: parameter.default
            for name, parameter in signature.parameters.items()
            if name != 'self'}


def summarize_none(decision):
    """NONE の理由を1行にまとめる（ログ用）."""
    no_ik = sum(1 for reason in decision.rejected if 'IKの解なし' in reason)
    first = decision.rejected[0] if decision.rejected else 'なし'
    return (
        f'候補{len(decision.found)}個すべて不可'
        f'（IKの解なし {no_ik}個 / 作業領域外 {len(decision.rejected) - no_ik}個）。'
        f'先頭の理由: {first}')
