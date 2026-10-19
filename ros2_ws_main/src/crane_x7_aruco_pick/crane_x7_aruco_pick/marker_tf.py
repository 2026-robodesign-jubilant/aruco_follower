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


class MarkerTf(Node):
    """base_link基準のマーカ位置姿勢を定期的に取得して表示する."""

    def __init__(self):
        super().__init__('marker_tf')

        # フレーム名は起動時に差し替えられるようパラメータにしておく
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('marker_frame', 'marker_0')
        self.base_frame = self.get_parameter('base_frame').value
        self.marker_frame = self.get_parameter('marker_frame').value

        self.get_logger().info(
            f'start: {self.base_frame} -> {self.marker_frame}')

        # 0.5秒ごとにon_timerを呼ぶ
        self.timer = self.create_timer(0.5, self.on_timer)

    def on_timer(self):
        self.get_logger().info('tick')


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
