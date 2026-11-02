# 1フレーム分の検出結果。
# 画像加工側はこれと同じ header.stamp の画像に対して射影変換をかける。

# 検出に使った画像のheaderをそのまま引き継ぐ
std_msgs/Header header

uint32 image_width
uint32 image_height

# 検出できたマーカだけが入る。1個も無いフレームでは空の配列を配信する
# （ノードが生きていることと区別できるように）。
# 並び順はOpenCVの検出順でID順ではないので、marker_id で引き当てること
MarkerCorners[] markers
