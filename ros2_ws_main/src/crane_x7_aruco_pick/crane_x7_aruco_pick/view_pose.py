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
紙面を見るカメラ視点の候補を作る.

ROSにもMoveItにも依存しないので、実機もコンテナも無しで検証できる。
marker_tf.py と同じ方針。

理想は「紙の法線上、目標距離の点から正対する」こと。そこに解が無いとき
どれだけ譲るかを、法線からのずれ角thetaと距離の差で測る。
どの候補もカメラは重心を向くので、紙は常に画像の中心に来る。
"""

from collections import namedtuple
import math

import numpy as np

from scipy.spatial.transform import Rotation

# 理想からの譲り方。cost_mode で選ぶ
#   weighted       : theta と距離差を重み付きで足す
#   angle_first    : theta を優先し、同点なら距離差で比べる
#   distance_first : 距離差を優先し、同点なら theta で比べる
COST_MODES = ('weighted', 'angle_first', 'distance_first')

ViewCandidate = namedtuple(
    'ViewCandidate', ['theta_deg', 'distance', 'position', 'rotation'])

_EPS = 1e-9


def _unit(vector):
    norm = np.linalg.norm(vector)
    if norm < _EPS:
        raise ValueError('長さゼロのベクトルは正規化できない')
    return np.asarray(vector, dtype=float) / norm


def look_at(position, target, reference_x, roll_deg=0.0):
    """
    positionからtargetを見る手先姿勢を返す.

    手先のz軸（アプローチ軸 = カメラの光軸）がtargetを向く。
    reference_x は光軸まわりの回転の基準で、紙のx軸を渡すと画像の
    向きが紙に対して一定になる。roll_degはそこからさらに回す量。
    """
    position = np.asarray(position, dtype=float)
    target = np.asarray(target, dtype=float)
    axis_z = _unit(target - position)

    # 基準軸から光軸に平行な成分を抜く
    reference_x = np.asarray(reference_x, dtype=float)
    axis_x = reference_x - np.dot(reference_x, axis_z) * axis_z
    if np.linalg.norm(axis_x) < 1e-6:
        # 基準軸が光軸とほぼ平行。直交する適当な軸に逃がす
        fallback = np.eye(3)[int(np.argmin(np.abs(axis_z)))]
        axis_x = fallback - np.dot(fallback, axis_z) * axis_z
    axis_x = _unit(axis_x)
    axis_y = np.cross(axis_z, axis_x)

    rotation = Rotation.from_matrix(np.column_stack([axis_x, axis_y, axis_z]))
    if roll_deg:
        rotation = rotation * Rotation.from_euler('z', roll_deg, degrees=True)
    return rotation


def view_to_end_effector(position, rotation, offset_position, offset_rotation):
    """
    視点（カメラなど手先に固定された座標系）の目標を、手先の目標に直す.

    offset_position と offset_rotation は手先から見た視点の位置と回転。
    視点 = 手先 * offset なので、手先 = 視点 * offset^-1。
    """
    end_rotation = rotation * offset_rotation.inv()
    end_position = np.asarray(position, dtype=float) - end_rotation.apply(offset_position)
    return end_position, end_rotation


def _thetas(normal, max_tilt_deg, tilt_step_deg):
    """法線から鉛直へ向かう弧の上で試すずれ角[deg]を返す."""
    tilt_deg = math.degrees(
        math.acos(float(np.clip(normal[2], -1.0, 1.0))))
    limit = min(max_tilt_deg, tilt_deg)
    if limit <= _EPS:
        return [0.0]

    values = list(np.arange(0.0, limit, max(tilt_step_deg, _EPS)))
    # 鉛直ちょうど（theta = 紙の傾き）は実測で解がある既知の退避先なので
    # 刻みに乗らなくても必ず入れる
    if not values or abs(values[-1] - limit) > _EPS:
        values.append(limit)
    return [float(v) for v in values]


def _distances(target_distance, tolerance, step):
    """試す距離[m]を、目標に近い順に返す."""
    if tolerance <= _EPS:
        return [target_distance]
    offsets = [0.0]
    offset = max(step, _EPS)
    while offset <= tolerance + _EPS:
        offsets += [offset, -offset]
        offset += max(step, _EPS)
    return [target_distance + d for d in offsets if target_distance + d > _EPS]


def _sort_key(cost_mode, distance_cost_per_m, target_distance):
    """cost_modeに応じた並べ替えキーを返す."""
    if cost_mode == 'weighted':
        def key(candidate):
            gap = abs(candidate.distance - target_distance)
            return (candidate.theta_deg + distance_cost_per_m * gap,)
    elif cost_mode == 'angle_first':
        def key(candidate):
            return (candidate.theta_deg,
                    abs(candidate.distance - target_distance))
    elif cost_mode == 'distance_first':
        def key(candidate):
            return (abs(candidate.distance - target_distance),
                    candidate.theta_deg)
    else:
        raise ValueError(
            f'未知の cost_mode: {cost_mode}。'
            f'使えるのは {", ".join(COST_MODES)}')
    return key


def candidates(centroid, normal, target_distance, reference_x,
               max_tilt_deg=40.0, tilt_step_deg=5.0,
               distance_tolerance=0.0, distance_step=0.02,
               cost_mode='weighted', distance_cost_per_m=100.0,
               roll_deg=0.0):
    """
    理想から譲る量が小さい順に視点候補を返す.

    centroid へ向かって distance だけ離れた点を、法線から theta だけ
    ずらした方向に取る。theta は法線から鉛直へ向かう弧の上だけを探す
    （実測で鉛直向きには解があるため）。
    """
    centroid = np.asarray(centroid, dtype=float)
    normal = _unit(normal)
    if normal[2] < 0.0:
        # 法線は常に上向きに揃える。ArUcoの姿勢は裏返ることがある
        normal = -normal

    axis = np.cross(normal, [0.0, 0.0, 1.0])
    axis_norm = np.linalg.norm(axis)
    found = []
    for theta_deg in _thetas(normal, max_tilt_deg, tilt_step_deg):
        if axis_norm < _EPS or theta_deg <= _EPS:
            direction = normal
        else:
            direction = Rotation.from_rotvec(
                axis / axis_norm * math.radians(theta_deg)).apply(normal)
        for distance in _distances(
                target_distance, distance_tolerance, distance_step):
            position = centroid + direction * distance
            found.append(ViewCandidate(
                theta_deg=theta_deg,
                distance=distance,
                position=position,
                rotation=look_at(position, centroid, reference_x, roll_deg),
            ))

    found.sort(key=_sort_key(cost_mode, distance_cost_per_m, target_distance))
    return found
