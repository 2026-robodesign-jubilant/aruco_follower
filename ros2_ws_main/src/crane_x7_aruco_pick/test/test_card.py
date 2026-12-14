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

"""card の幾何を実機もROSも無しで確かめる."""

from crane_x7_aruco_pick.card import card_pose

import numpy as np

import pytest

from scipy.spatial.transform import Rotation

# 四隅マーカの中心どうしの間隔（210 x 148.5 mm の紙、余白 8 mm、マーカ 30 mm）
HALF_WIDTH = (0.210 - 2 * (0.008 + 0.015)) / 2
HALF_HEIGHT = (0.1485 - 2 * (0.008 + 0.015)) / 2
CENTER = np.array([0.30, 0.05, 0.05])


def corners(rotation, center=CENTER):
    """カードの座標系で 左上・右上・右下・左下 のマーカを置き、回して動かす."""
    local = [
        [-HALF_WIDTH, HALF_HEIGHT, 0.0],
        [HALF_WIDTH, HALF_HEIGHT, 0.0],
        [HALF_WIDTH, -HALF_HEIGHT, 0.0],
        [-HALF_WIDTH, -HALF_HEIGHT, 0.0],
    ]
    return [rotation.apply(p) + center for p in local]


@pytest.mark.parametrize('rpy_deg', [
    (0.0, 0.0, 0.0), (10.0, 0.0, 60.0), (-25.0, 15.0, 90.0), (40.0, -30.0, 200.0),
])
def test_recovers_center_and_axes(rpy_deg):
    """傾けて動かしたカードから、中心と x・z 軸がそのまま戻る."""
    rotation = Rotation.from_euler('xyz', rpy_deg, degrees=True)
    center, quat = card_pose(*corners(rotation))
    found = Rotation.from_quat(quat)
    assert np.allclose(center, CENTER, atol=1e-9)
    assert np.allclose(found.apply([1.0, 0.0, 0.0]), rotation.apply([1.0, 0.0, 0.0]),
                       atol=1e-9)
    assert np.allclose(found.apply([0.0, 0.0, 1.0]), rotation.apply([0.0, 0.0, 1.0]),
                       atol=1e-9)


def test_normal_points_out_of_the_card():
    """机に置いた（上を向いた）カードの法線は上向き。裏返すと下向きになる."""
    _, quat = card_pose(*corners(Rotation.identity()))
    assert Rotation.from_quat(quat).apply([0.0, 0.0, 1.0])[2] == pytest.approx(1.0)

    flipped = Rotation.from_euler('x', 180.0, degrees=True)
    _, quat = card_pose(*corners(flipped))
    assert Rotation.from_quat(quat).apply([0.0, 0.0, 1.0])[2] == pytest.approx(-1.0)


def test_noise_keeps_the_normal_within_a_degree():
    """各マーカの位置が 0.5 mm（標準偏差）ずれても、法線のずれは 1 度以内."""
    rotation = Rotation.from_euler('xyz', [20.0, 10.0, 30.0], degrees=True)
    rng = np.random.default_rng(0)
    for _ in range(100):
        noisy = [p + rng.normal(scale=0.0005, size=3) for p in corners(rotation)]
        _, quat = card_pose(*noisy)
        found = Rotation.from_quat(quat).apply([0.0, 0.0, 1.0])
        expected = rotation.apply([0.0, 0.0, 1.0])
        angle = np.degrees(np.arccos(np.clip(np.dot(found, expected), -1.0, 1.0)))
        assert angle < 1.0


def test_collinear_points_raise():
    """一直線に並んだ点では向きが決まらない."""
    points = [[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.2, 0.0, 0.0], [0.3, 0.0, 0.0]]
    with pytest.raises(ValueError, match='一直線'):
        card_pose(*points)
