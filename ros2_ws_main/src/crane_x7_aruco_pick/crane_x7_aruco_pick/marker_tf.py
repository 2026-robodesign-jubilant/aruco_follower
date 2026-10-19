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

"""ArUcoマーカのTFを読み取って位置姿勢をログ出力するノード."""

import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_ros import TransformException, TransformListener
from tf2_ros.buffer import Buffer


class MarkerTf(Node):
    """base_link基準のマーカ位置姿勢を定期的に取得して表示する."""

    def __init__(self):
        super().__init__('marker_tf')

        # フレーム名は起動時に差し替えられるようパラメータにしておく
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('marker_frame', 'marker_0')
        self.base_frame = self.get_parameter('base_frame').value
        self.marker_frame = self.get_parameter('marker_frame').value

        # TFを蓄えるバッファと、それを埋めるリスナー
        # listenerは変数に保持しないとGCされて購読が止まる
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info(
            f'start: {self.base_frame} -> {self.marker_frame}')

        # 0.5秒ごとにon_timerを呼ぶ
        self.timer = self.create_timer(0.5, self.on_timer)

    def on_timer(self):
        try:
            # 「marker_frameの原点をbase_frame座標系で表した位置姿勢」を取得する
            # 第3引数のTime()は時刻ゼロ = 利用可能な最新の変換、という意味
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, self.marker_frame, rclpy.time.Time())
        except TransformException as ex:
            # マーカが画角から外れると毎回ここに来るのでthrottleで間引く
            self.get_logger().warn(
                f'lookup failed: {ex}', throttle_duration_sec=2.0)
            return

        t = tf.transform.translation
        q = tf.transform.rotation

        # クォータニオンをRPY[deg]に変換（姿勢が妥当か目視するため）
        rpy = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler(
            'xyz', degrees=True)

        # TFが観測された時刻から現在までの遅延[s]
        # マーカを隠すとこの値が増え続ける = 古い値が残り続けることが分かる
        # static_transform_publisher のTFはstampが0なので遅延は計算しない
        stamp = rclpy.time.Time.from_msg(tf.header.stamp)
        if stamp.nanoseconds == 0:
            delay_str = 'static'
        else:
            delay = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            delay_str = f'{delay:.2f}s'

        self.get_logger().info(
            f'xyz=[{t.x:+.3f}, {t.y:+.3f}, {t.z:+.3f}] '
            f'rpy=[{rpy[0]:+7.1f}, {rpy[1]:+7.1f}, {rpy[2]:+7.1f}] '
            f'delay={delay_str}')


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
