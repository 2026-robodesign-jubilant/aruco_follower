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
四隅マーカ 4 個の TF から、カードの中心の TF（card_center）を出すノード.

4 個そろって新しいときだけ出す。1 個でも欠けたら出さないので、
card_center を追う側（follow_marker スキルなど）は「見失った」と同じ扱いになる。
欠けたまま重心へ動くと、さらにマーカを失って戻れなくなる（docs/plan.md の I4）。

TF の時刻は 4 個のうち一番古いものにする。追う側の鮮度の判定（max_age）が、
そのまま検出の古さとして効く（偽マーカの static TF だけは時刻が 0 なので今の時刻）。
"""

from crane_x7_aruco_pick.card import card_pose

from geometry_msgs.msg import TransformStamped

import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster, TransformException, TransformListener
from tf2_ros.buffer import Buffer


class CardTf(Node):
    """marker_<id> 4 個から card_center を求めて TF に出す."""

    def __init__(self):
        super().__init__('card_tf')
        # マーカの TF の親（aruco_opencv は画像の frame_id を親にする）
        self.declare_parameter('reference_frame', 'camera_infra1_optical_frame')
        # PDF の配置で 左上・右上・右下・左下 の ID
        self.declare_parameter('marker_ids', [1, 2, 3, 4])
        self.declare_parameter('output_frame', 'card_center')
        self.declare_parameter('rate', 15.0)
        # これより古いマーカは見えていない扱い [s]。0 以下なら見ない
        self.declare_parameter('max_age', 0.5)
        # 4 個の時刻のばらつきの上限 [s]。違う画像の検出を混ぜない
        self.declare_parameter('max_stamp_spread', 0.1)

        self.reference_frame = self.get_parameter('reference_frame').value
        self.marker_frames = [
            f'marker_{i}' for i in self.get_parameter('marker_ids').value]
        self.output_frame = self.get_parameter('output_frame').value
        self.max_age = self.get_parameter('max_age').value
        self.max_stamp_spread = self.get_parameter('max_stamp_spread').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(
            1.0 / self.get_parameter('rate').value, self.on_timer)
        self.get_logger().info(
            f'{", ".join(self.marker_frames)} から {self.reference_frame} -> '
            f'{self.output_frame} を出す')

    def on_timer(self):
        found = {}
        missing = []
        now = self.get_clock().now()
        for frame in self.marker_frames:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.reference_frame, frame, rclpy.time.Time())
            except TransformException:
                missing.append(frame)
                continue
            stamp = rclpy.time.Time.from_msg(tf.header.stamp)
            # static_transform_publisher の TF は stamp が 0 なので古さを測らない
            age = 0.0 if stamp.nanoseconds == 0 else (now - stamp).nanoseconds * 1e-9
            if 0.0 < self.max_age < age:
                missing.append(frame)
                continue
            found[frame] = tf

        if missing:
            self.get_logger().info(
                f'マーカがそろわない（無い・古い: {", ".join(missing)}）',
                throttle_duration_sec=2.0)
            return

        stamps = [rclpy.time.Time.from_msg(tf.header.stamp) for tf in found.values()]
        oldest = min(stamps)
        spread = (max(stamps) - oldest).nanoseconds * 1e-9
        if spread > self.max_stamp_spread:
            self.get_logger().info(
                f'マーカの時刻がそろわない（{spread:.2f}s）', throttle_duration_sec=2.0)
            return

        points = []
        for frame in self.marker_frames:
            t = found[frame].transform.translation
            points.append((t.x, t.y, t.z))
        try:
            center, quat = card_pose(*points)
        except ValueError as ex:
            self.get_logger().warn(str(ex), throttle_duration_sec=2.0)
            return

        out = TransformStamped()
        # static_transform_publisher の偽マーカは時刻が 0。そのまま出すと、
        # 動いているアームの TF と時刻が合わずにつなげないので、今の時刻にする
        out.header.stamp = (now if oldest.nanoseconds == 0 else oldest).to_msg()
        out.header.frame_id = self.reference_frame
        out.child_frame_id = self.output_frame
        out.transform.translation.x = float(center[0])
        out.transform.translation.y = float(center[1])
        out.transform.translation.z = float(center[2])
        (out.transform.rotation.x, out.transform.rotation.y,
         out.transform.rotation.z, out.transform.rotation.w) = (float(q) for q in quat)
        self.broadcaster.sendTransform(out)


def main(args=None):
    rclpy.init(args=args)
    node = CardTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
