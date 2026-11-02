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

"""ArUcoマーカの画像上の四隅を配信するノード."""

from crane_x7_aruco_msgs.msg import ArucoCorners, MarkerCorners

import cv2

from cv_bridge import CvBridge

from geometry_msgs.msg import Point32

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image

# aruco_opencv の marker_dict パラメータと同じ綴りで引けるようにする。
# 両ノードで違う辞書を指すと、TFは出るのに四隅が出ないという状態になる
DICTS = {
    '4X4_50': cv2.aruco.DICT_4X4_50,
    '4X4_100': cv2.aruco.DICT_4X4_100,
    '4X4_250': cv2.aruco.DICT_4X4_250,
    '4X4_1000': cv2.aruco.DICT_4X4_1000,
    '5X5_50': cv2.aruco.DICT_5X5_50,
    '5X5_100': cv2.aruco.DICT_5X5_100,
    '6X6_50': cv2.aruco.DICT_6X6_50,
    '6X6_250': cv2.aruco.DICT_6X6_250,
    'ARUCO_ORIGINAL': cv2.aruco.DICT_ARUCO_ORIGINAL,
}


class MarkerCornersNode(Node):
    """
    画像を購読してマーカの四隅を画素座標で配信する.

    姿勢推定は通さない。平面マーカの姿勢には正対付近で反転あいまいさが
    あるので、射影変換には姿勢から投影し直した点ではなく、検出した
    画素座標をそのまま使うほうが正確で安定する。

    aruco_opencv とは別に検出し直している。検出条件がずれると
    「TFは出るのに四隅が出ない」ことになるので、marker_dict は
    両方のノードに同じ値を渡すこと。
    """

    def __init__(self):
        super().__init__('marker_corners')
        self._logger = self.get_logger()

        self.declare_parameter('image_topic', '/camera/color/image_raw')
        # aruco_opencv の既定値と合わせてある
        self.declare_parameter('marker_dict', '4X4_50')
        # サブピクセル精緻化。射影変換の精度に効くので既定で有効
        self.declare_parameter('corner_refine', True)

        dict_name = self.get_parameter('marker_dict').value
        if dict_name not in DICTS:
            raise ValueError(
                f'未知の marker_dict: {dict_name}。'
                f'使えるのは {", ".join(sorted(DICTS))}')

        # cv2 4.6 系のAPI。4.7以降は cv2.aruco.ArucoDetector に変わる
        self._dictionary = cv2.aruco.Dictionary_get(DICTS[dict_name])
        self._params = cv2.aruco.DetectorParameters_create()
        if self.get_parameter('corner_refine').value:
            self._params.cornerRefinementMethod = \
                cv2.aruco.CORNER_REFINE_SUBPIX

        self._bridge = CvBridge()
        self._seen = False

        image_topic = self.get_parameter('image_topic').value
        self._publisher = self.create_publisher(
            ArucoCorners, 'aruco_corners', 10)
        # カメラ画像はbest effortで流れてくるのでQoSを合わせる
        self._subscription = self.create_subscription(
            Image, image_topic, self.on_image, qos_profile_sensor_data)

        self._logger.info(
            f'{image_topic} を購読して aruco_corners へ配信する '
            f'(辞書 {dict_name})')

    def on_image(self, image):
        """1フレーム分の四隅を配信する."""
        gray = self._bridge.imgmsg_to_cv2(image, desired_encoding='mono8')
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, self._dictionary, parameters=self._params)

        message = ArucoCorners()
        # 画像加工側が元画像と対応づけられるよう、headerはそのまま渡す
        message.header = image.header
        message.image_width = image.width
        message.image_height = image.height

        if ids is not None:
            for quad, marker_id in zip(corners, ids.flatten()):
                marker = MarkerCorners()
                marker.marker_id = int(marker_id)
                marker.corners = [
                    Point32(x=float(x), y=float(y), z=0.0)
                    for x, y in quad.reshape(4, 2)
                ]
                message.markers.append(marker)

        self._publisher.publish(message)

        # 最初の検出だけは出す。見えているかどうかの確認が一番知りたい
        if message.markers and not self._seen:
            self._seen = True
            found = sorted(m.marker_id for m in message.markers)
            self._logger.info(f'マーカを検出: {found}')


def main(args=None):
    rclpy.init(args=args)
    node = MarkerCornersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
