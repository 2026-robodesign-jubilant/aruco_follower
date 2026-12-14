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
決まった動き（tired, look_around など）を関節角の列にする.

定義は config/motions.yaml。ROSにもMoveItにも依存しない。
"""

from collections import namedtuple
import math

import yaml

# offsets_deg    : 待機姿勢からのずれ [deg] の列（intensity 1.0 のとき）
# velocity_scale : 再生速度。None なら呼ぶ側の既定値
Motion = namedtuple('Motion', ['offsets_deg', 'velocity_scale'])


def load_motions(path, joint_count=7):
    """motions.yaml を読み、{名前: Motion} を返す."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    motions = {}
    for name, spec in (data.get('motions') or {}).items():
        offsets = [list(map(float, point)) for point in spec['waypoints']]
        for point in offsets:
            if len(point) != joint_count:
                raise ValueError(
                    f'{name}: 関節の数が {len(point)} 個（{joint_count} 個必要）')
        motions[name] = Motion(offsets, spec.get('velocity_scale'))
    return motions


def waypoints(motion, base_deg, intensity):
    """待機姿勢 base_deg にずれを intensity 倍して足した関節角 [rad] の列."""
    scale = min(max(intensity, 0.0), 1.0)
    return [
        [math.radians(base + scale * offset)
         for base, offset in zip(base_deg, point)]
        for point in motion.offsets_deg
    ]
