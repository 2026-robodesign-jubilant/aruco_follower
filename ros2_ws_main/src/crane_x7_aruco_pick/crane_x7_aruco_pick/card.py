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
四隅マーカ 4 個の位置から、カードの中心と向きを求める（ROS に依存しない）.

個々のマーカの姿勢は使わない。小さいマーカは正対付近で姿勢の解が 2 つに割れ、
法線が周期ごとに飛ぶ（docs/plan.md の I3）。4 点に平面を当てはめれば、
法線は位置だけから決まる。

マーカの並びは PDF の配置で 左上 p1・右上 p2・右下 p3・左下 p4。
出力する向きは ArUco のマーカと同じく x が右、y が上、z が紙の外向き。
"""

import numpy as np

from scipy.spatial.transform import Rotation

# これより短い辺や法線は、向きが決まらないとみなす [m]
_EPSILON = 1e-6


def card_pose(p1, p2, p3, p4):
    """
    4 隅のマーカの中心から、カードの中心とクォータニオン (x, y, z, w) を返す.

    点が一直線に並ぶなど、向きが決まらないときは ValueError。
    """
    points = np.array([p1, p2, p3, p4], dtype=float)
    center = points.mean(axis=0)

    # 平面の当てはめ: 最小の特異値の方向が法線
    normal = np.linalg.svd(points - center)[2][2]

    # 辺の中点どうしを結んで、カードの右と上を決める
    right = (points[1] + points[2]) / 2.0 - (points[0] + points[3]) / 2.0
    up = (points[0] + points[1]) / 2.0 - (points[3] + points[2]) / 2.0
    facing = np.cross(right, up)
    if np.linalg.norm(facing) < _EPSILON:
        raise ValueError('4 点から向きが決まらない（一直線に並んでいる）')
    # SVD の法線は符号が決まらないので、右 x 上 の向き（紙の外向き）に合わせる
    if np.dot(normal, facing) < 0.0:
        normal = -normal

    # x を法線と直交するように直し、y は z x x
    axis_x = right - np.dot(right, normal) * normal
    axis_x /= np.linalg.norm(axis_x)
    axis_y = np.cross(normal, axis_x)
    rotation = Rotation.from_matrix(np.column_stack([axis_x, axis_y, normal]))
    return center, tuple(rotation.as_quat())
