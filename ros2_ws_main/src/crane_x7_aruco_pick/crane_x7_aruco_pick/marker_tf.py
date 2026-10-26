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

"""ArUcoマーカのTFを取得する共通処理と、単体確認用のノード."""

from collections import namedtuple

import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_ros import TransformException, TransformListener
from tf2_ros.buffer import Buffer

# 位置[m]、RPY[deg]、クォータニオン(x, y, z, w)、TFが観測されてからの経過時間[s]
MarkerPose = namedtuple('MarkerPose', ['x', 'y', 'z', 'rpy', 'quat', 'age'])


class MarkerTracker:
    """base_frame基準のマーカ位置姿勢を取得し、古すぎる値を弾く."""

    def __init__(self, node, base_frame, marker_frame, max_age_sec=0.0):
        """max_age_secが0以下のときは鮮度チェックを行わない."""
        self._node = node
        self._logger = node.get_logger()
        self.base_frame = base_frame
        self.marker_frame = marker_frame
        self.max_age_sec = max_age_sec

        self.tf_buffer = Buffer()
        # spin_thread=Trueにすると専用スレッドでTFを受信し続ける。
        # MoveItの実行でこちらのコールバックが数秒ブロックされても
        # TFが取りこぼされない（追従ノードではこれが必須）。
        self.tf_listener = TransformListener(
            self.tf_buffer, node, spin_thread=True)

    def lookup(self):
        """最新のマーカ位置姿勢を返す。取得できない / 古すぎる場合はNone."""
        try:
            # 「marker_frameの原点をbase_frame座標系で表した位置姿勢」を得る。
            # 第3引数のTime()は時刻ゼロ = 利用可能な最新の変換、という意味。
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, self.marker_frame, rclpy.time.Time())
        except TransformException as ex:
            self._logger.warn(
                f'TF取得失敗: {ex}', throttle_duration_sec=2.0)
            return None

        age = self._age_of(tf)
        if 0.0 < self.max_age_sec < age:
            self._logger.warn(
                f'TFが古い ({age:.2f}s > {self.max_age_sec:.2f}s): '
                'マーカを見失っている可能性', throttle_duration_sec=2.0)
            return None

        t = tf.transform.translation
        q = tf.transform.rotation
        quat = (q.x, q.y, q.z, q.w)
        rpy = Rotation.from_quat(quat).as_euler('xyz', degrees=True)
        return MarkerPose(t.x, t.y, t.z, tuple(rpy), quat, age)

    def _age_of(self, tf):
        """TFが観測されてからの経過時間[s]を返す."""
        stamp = rclpy.time.Time.from_msg(tf.header.stamp)
        if stamp.nanoseconds == 0:
            # static_transform_publisherのTFはstampが0なので経過時間は測れない
            return 0.0
        return (self._node.get_clock().now() - stamp).nanoseconds * 1e-9


class MarkerTf(Node):
    """マーカ位置姿勢を定期的にログ出力するだけの確認用ノード."""

    def __init__(self):
        super().__init__('marker_tf')

        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('marker_frame', 'marker_0')
        # 確認用なので既定では鮮度チェックを切り、ageをそのまま表示する
        self.declare_parameter('max_age', 0.0)

        base_frame = self.get_parameter('base_frame').value
        marker_frame = self.get_parameter('marker_frame').value
        max_age = self.get_parameter('max_age').value

        self.tracker = MarkerTracker(self, base_frame, marker_frame, max_age)
        self.get_logger().info(f'start: {base_frame} -> {marker_frame}')

        self.timer = self.create_timer(0.5, self.on_timer)

    def on_timer(self):
        pose = self.tracker.lookup()
        if pose is None:
            return
        self.get_logger().info(
            f'xyz=[{pose.x:+.3f}, {pose.y:+.3f}, {pose.z:+.3f}] '
            f'rpy=[{pose.rpy[0]:+7.1f}, {pose.rpy[1]:+7.1f}, '
            f'{pose.rpy[2]:+7.1f}] age={pose.age:.2f}s')


def main(args=None):
    rclpy.init(args=args)

    node = MarkerTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
