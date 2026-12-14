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

"""ViewpointSelector の判断を、IKを偽物の関数にして確かめる."""

from collections import namedtuple

from crane_x7_aruco_pick.viewpoint import (
    HOLD, MOVE, NONE, selector_defaults, summarize_none, ViewpointSelector)

import numpy as np

import pytest

from scipy.spatial.transform import Rotation

# marker_tf.MarkerPose と同じ形。ROS を import しないよう自前で作る
Pose = namedtuple('Pose', ['x', 'y', 'z', 'quat'])


def marker(x=0.30, y=0.05, z=0.05, roll_deg=0.0, yaw_deg=0.0):
    quat = Rotation.from_euler(
        'xyz', [roll_deg, 0.0, yaw_deg], degrees=True).as_quat()
    return Pose(x, y, z, quat)


def always(position, quat):
    return True


def never(position, quat):
    return False


def ik_from_theta(min_theta_deg, selector, pose):
    """IK の偽物。theta が min_theta_deg 以上の候補だけ通る."""
    feasible = {
        tuple(np.round(c.position, 9))
        for c in selector.candidates(pose) if c.theta_deg >= min_theta_deg - 1e-6}
    return lambda position, quat: tuple(np.round(position, 9)) in feasible


def test_first_decision_moves_to_the_ideal_view():
    """前回の視点が無ければ、正対する理想の視点へ動く."""
    selector = ViewpointSelector()
    decision = selector.decide(marker(roll_deg=20.0), always)
    assert decision.kind == MOVE
    assert decision.candidate.theta_deg == pytest.approx(0.0)
    assert decision.candidate.distance == pytest.approx(0.25)


def test_holds_after_commit_while_marker_is_still():
    """動き終えて commit したら、マーカが止まっている限り動かない."""
    selector = ViewpointSelector()
    pose = marker(roll_deg=20.0)
    moved = selector.decide(pose, always)
    selector.commit(moved.candidate)

    decision = selector.decide(pose, always)
    assert decision.kind == HOLD
    assert decision.candidate.theta_deg == pytest.approx(moved.candidate.theta_deg)


def test_without_commit_it_keeps_asking_to_move():
    """動作が途中で止まり commit しなかったら、次も動こうとする."""
    selector = ViewpointSelector()
    pose = marker(roll_deg=20.0)
    selector.decide(pose, always)
    assert selector.decide(pose, always).kind == MOVE


def test_reset_forgets_the_last_view():
    """
    忘れた後（reset 後）は同じ姿勢でも動く.

    別の動作でアームが動いたあと、前回の視点にいる前提で hold しないため。
    """
    selector = ViewpointSelector()
    pose = marker(roll_deg=20.0)
    selector.commit(selector.decide(pose, always).candidate)
    selector.reset()
    assert selector.decide(pose, always).kind == MOVE


def test_yields_theta_when_ideal_has_no_ik():
    """理想の視点に IK の解が無ければ、解がある最小の theta まで譲る."""
    selector = ViewpointSelector()
    pose = marker(roll_deg=30.0)
    decision = selector.decide(pose, ik_from_theta(15.0, selector, pose))
    assert decision.kind == MOVE
    assert decision.candidate.theta_deg == pytest.approx(15.0)


def test_keeps_the_yielded_view_even_if_better_one_becomes_feasible():
    """
    IK の判定が境界でぶれても、いまの視点を持ち続ける.

    これが無いとマーカが止まっていても theta が往復してアームが動き続ける。
    """
    selector = ViewpointSelector()
    pose = marker(roll_deg=30.0)
    first = selector.decide(pose, ik_from_theta(15.0, selector, pose))
    selector.commit(first.candidate)

    decision = selector.decide(pose, always)
    assert decision.kind == HOLD
    assert decision.candidate.theta_deg == pytest.approx(15.0)


def test_small_marker_motion_is_ignored_and_large_one_is_followed():
    """閾値未満の動き（検出ノイズ）では動かず、超えたら動く."""
    selector = ViewpointSelector(move_threshold=0.02)
    selector.commit(selector.decide(marker(x=0.30), always).candidate)

    assert selector.decide(marker(x=0.305), always).kind == HOLD
    assert selector.decide(marker(x=0.34), always).kind == MOVE


def test_none_when_no_candidate_has_ik():
    selector = ViewpointSelector()
    decision = selector.decide(marker(roll_deg=20.0), never)
    assert decision.kind == NONE
    assert decision.candidate is None
    assert len(decision.rejected) == len(decision.found)
    assert 'IKの解なし' in summarize_none(decision)


def test_out_of_workspace_is_rejected_before_ik():
    """作業領域外の候補は IK を叩かずに棄却する."""
    calls = []

    def counting(position, quat):
        calls.append(position)
        return True

    selector = ViewpointSelector(max_radius=0.45)
    decision = selector.decide(marker(x=0.80), counting)
    assert decision.kind == NONE
    assert calls == []
    assert '遠すぎる' in decision.rejected[0]


def test_unknown_cost_mode_is_rejected():
    with pytest.raises(ValueError):
        ViewpointSelector(cost_mode='closest')


def test_selector_defaults_match_constructor():
    """ノードのパラメータ宣言に使う既定値が、そのまま渡せる."""
    defaults = selector_defaults()
    assert 'hover_offset' in defaults and 'self' not in defaults
    ViewpointSelector(**defaults)
