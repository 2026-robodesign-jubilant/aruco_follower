# 画像上で検出した1個のマーカ

uint16 marker_id

# 四隅の画素座標 [px]。cv2.aruco.detectMarkers の順序で、
# マーカ自身の向きで見て左上から時計回り。zは常に0
geometry_msgs/Point32[4] corners
