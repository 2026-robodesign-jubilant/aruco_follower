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

"""決まった動きの定義と、関節の可動範囲を確かめる."""

import math
import os

from crane_x7_aruco_pick.arm import ArmController
from crane_x7_aruco_pick.motions import load_motions, Motion, waypoints

import pytest

MOTIONS_YAML = os.path.join(
    os.path.dirname(__file__), '..', 'config', 'motions.yaml')

# crane_x7_description の可動範囲 [deg]
JOINT_LIMITS_DEG = [
    (-157, 157), (-92, 92), (-157, 157), (-161, 0),
    (-157, 157), (-90, 90), (-167, 167)]


def test_intensity_scales_the_offsets():
    motion = Motion([[10, 0, 0, 0, 0, 0, 0]], None)
    base = [0, 90, 0, -160, 0, -50, 90]
    half = waypoints(motion, base, 0.5)[0]
    assert math.degrees(half[0]) == pytest.approx(5.0)
    assert math.degrees(half[1]) == pytest.approx(90.0)


def test_intensity_is_clamped():
    motion = Motion([[10, 0, 0, 0, 0, 0, 0]], None)
    base = [0] * 7
    assert math.degrees(waypoints(motion, base, 3.0)[0][0]) == pytest.approx(10.0)
    assert math.degrees(waypoints(motion, base, -1.0)[0][0]) == pytest.approx(0.0)


@pytest.mark.parametrize('name', ['tired', 'look_around'])
def test_defined_motions_stay_within_joint_limits(name):
    """待機姿勢から intensity 1.0 で動いても可動範囲を出ない."""
    motion = load_motions(MOTIONS_YAML)[name]
    for point in waypoints(motion, ArmController.WATCH_POSE_DEG, 1.0):
        for value, (lower, upper) in zip(point, JOINT_LIMITS_DEG):
            assert lower <= math.degrees(value) <= upper


def test_wrong_joint_count_is_rejected(tmp_path):
    path = tmp_path / 'motions.yaml'
    path.write_text('motions:\n  bad:\n    waypoints:\n      - [1, 2, 3]\n')
    with pytest.raises(ValueError):
        load_motions(str(path))
