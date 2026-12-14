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

"""view_pose の幾何を実機もROSも無しで確かめる."""

import math

from crane_x7_aruco_pick.view_pose import candidates, look_at, view_to_end_effector

import numpy as np

import pytest

from scipy.spatial.transform import Rotation

CENTROID = np.array([0.30, 0.05, 0.05])
DISTANCE = 0.25


def tilted_normal(roll_deg, yaw_deg):
    """roll, yaw だけ傾いた紙の法線とx軸を返す."""
    rotation = Rotation.from_euler(
        'xyz', [roll_deg, 0.0, yaw_deg], degrees=True)
    return rotation.apply([0.0, 0.0, 1.0]), rotation.apply([1.0, 0.0, 0.0])


def optical_axis(candidate):
    """手先のz軸（カメラの光軸）."""
    return candidate.rotation.apply([0.0, 0.0, 1.0])


@pytest.mark.parametrize('roll_deg,yaw_deg', [
    (0.0, 0.0), (10.0, 60.0), (25.0, 90.0), (40.0, 30.0),
])
def test_optical_axis_hits_the_centroid(roll_deg, yaw_deg):
    """どの候補でも光軸が重心を通る（紙が画像の中心に来る）."""
    normal, reference_x = tilted_normal(roll_deg, yaw_deg)
    for candidate in candidates(CENTROID, normal, DISTANCE, reference_x):
        to_centroid = CENTROID - candidate.position
        to_centroid /= np.linalg.norm(to_centroid)
        assert np.allclose(optical_axis(candidate), to_centroid, atol=1e-9)


def test_first_candidate_is_the_ideal_one():
    """先頭は法線上・目標距離、つまり正対する理想の視点."""
    normal, reference_x = tilted_normal(25.0, 60.0)
    best = candidates(CENTROID, normal, DISTANCE, reference_x)[0]
    assert best.theta_deg == pytest.approx(0.0)
    assert best.distance == pytest.approx(DISTANCE)
    assert np.allclose(best.position, CENTROID + normal * DISTANCE)


def test_distance_is_kept():
    """距離を譲らない設定なら、全候補が重心から目標距離にある."""
    normal, reference_x = tilted_normal(30.0, 45.0)
    for candidate in candidates(CENTROID, normal, DISTANCE, reference_x):
        assert np.linalg.norm(
            candidate.position - CENTROID) == pytest.approx(DISTANCE)


def test_last_candidate_looks_straight_down():
    """最後まで譲ると真上から見下ろす姿勢になる（実測で解がある退避先）."""
    normal, reference_x = tilted_normal(30.0, 60.0)
    found = candidates(CENTROID, normal, DISTANCE, reference_x,
                       cost_mode='angle_first')
    assert found[-1].theta_deg == pytest.approx(30.0, abs=1e-6)
    assert np.allclose(optical_axis(found[-1]), [0.0, 0.0, -1.0], atol=1e-9)


def test_flat_paper_has_nothing_to_give_up():
    """平らな紙では正対がそのまま鉛直なので候補は1つ."""
    normal, reference_x = tilted_normal(0.0, 0.0)
    found = candidates(CENTROID, normal, DISTANCE, reference_x)
    assert len(found) == 1
    assert found[0].theta_deg == pytest.approx(0.0)


def test_flipped_normal_is_corrected():
    """ArUcoの姿勢が裏返っても、上向きの法線として扱う."""
    normal, reference_x = tilted_normal(20.0, 40.0)
    upward = candidates(CENTROID, normal, DISTANCE, reference_x)[0]
    flipped = candidates(CENTROID, -normal, DISTANCE, reference_x)[0]
    assert np.allclose(upward.position, flipped.position)


def test_cost_modes_order_differently():
    """3つの方式で候補の並びが変わる."""
    normal, reference_x = tilted_normal(30.0, 60.0)
    common = {'max_tilt_deg': 30.0, 'tilt_step_deg': 10.0,
              'distance_tolerance': 0.06, 'distance_step': 0.03}

    def thetas(found):
        return [c.theta_deg for c in found]

    def gaps(found):
        # 0.25+0.03 と 0.25-0.03 では差の浮動小数表現がずれるので丸める
        return [round(abs(c.distance - DISTANCE), 9) for c in found]

    angle_first = candidates(CENTROID, normal, DISTANCE, reference_x,
                             cost_mode='angle_first', **common)
    distance_first = candidates(CENTROID, normal, DISTANCE, reference_x,
                                cost_mode='distance_first', **common)

    # 角度優先: thetaが単調に増える。同じthetaの中で距離を使い切る
    assert thetas(angle_first) == sorted(thetas(angle_first))
    assert gaps(angle_first[:5]) == sorted(gaps(angle_first[:5]))
    assert set(thetas(angle_first[:5])) == {0.0}

    # 距離優先: 距離差が単調に増える。同じ距離の中でthetaを使い切る
    assert gaps(distance_first) == sorted(gaps(distance_first))
    assert set(gaps(distance_first[:4])) == {0.0}

    # 重み付き和は、重みの大小で上の2つの間を行き来する
    cheap_distance = candidates(CENTROID, normal, DISTANCE, reference_x,
                                cost_mode='weighted',
                                distance_cost_per_m=0.0, **common)
    dear_distance = candidates(CENTROID, normal, DISTANCE, reference_x,
                               cost_mode='weighted',
                               distance_cost_per_m=1.0e6, **common)
    assert thetas(cheap_distance) == thetas(angle_first)
    assert gaps(dear_distance) == gaps(distance_first)


def test_unknown_cost_mode_is_rejected():
    normal, reference_x = tilted_normal(10.0, 0.0)
    with pytest.raises(ValueError, match='cost_mode'):
        candidates(CENTROID, normal, DISTANCE, reference_x,
                   cost_mode='cheapest')


def test_look_at_roll_turns_about_the_optical_axis():
    """roll_degは光軸まわりだけを回す（光軸は変わらない）."""
    position = CENTROID + np.array([0.0, 0.0, DISTANCE])
    straight = look_at(position, CENTROID, [1.0, 0.0, 0.0])
    rolled = look_at(position, CENTROID, [1.0, 0.0, 0.0], roll_deg=37.0)
    assert np.allclose(straight.apply([0, 0, 1]), rolled.apply([0, 0, 1]),
                       atol=1e-9)
    turned = (straight.inv() * rolled).magnitude()
    assert math.degrees(turned) == pytest.approx(37.0)


def test_view_to_end_effector_puts_the_view_on_the_target():
    """手先の目標に直したあと、手先にずれを足すと視点の目標に戻る."""
    view_position = np.array([0.30, 0.05, 0.30])
    view_rotation = Rotation.from_euler('xyz', [180.0, 10.0, 30.0], degrees=True)
    # D435 の infra1 の光学座標系くらいのずれ
    offset_position = np.array([0.0, 0.032, 0.0191])
    offset_rotation = Rotation.from_euler('xyz', [-90.0, 0.0, -90.0], degrees=True)

    end_position, end_rotation = view_to_end_effector(
        view_position, view_rotation, offset_position, offset_rotation)

    assert np.allclose(end_position + end_rotation.apply(offset_position), view_position)
    assert np.allclose((end_rotation * offset_rotation).as_matrix(),
                       view_rotation.as_matrix())
