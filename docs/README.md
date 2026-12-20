# 設計ノート

CRANE-X7 + RealSense D435（手先に固定）で ArUco マーカを追従し、
最終的に四隅マーカで紙面を補正して OCR へ渡すまでの設計記録。

| ファイル | 内容 |
|---|---|
| [findings.md](findings.md) | 測定結果。どの姿勢なら IK の解があるか、四隅が画角に入る距離、測定方法 |
| [plan.md](plan.md) | 既知の問題（Issue 8 件）と作業（TODO 9 件、合格条件つき） |

## いまの状態

**この節は 2026-11-02 時点の記録。** そのあと 2026-12-14 に、次の 3 つが入った。いまの使い方は、リポジトリ直下の [README.md](../README.md) を参照。

- 四隅マーカのカードの中心へ正対する（`card_tf.py`。下の「四隅マーカでの紙面追従は未着手」は、いまは実装済み）
- BT から呼ぶアームのスキルサーバ（`arm_skill_server.py`）
- アームの動かし方を、MoveItPy から move_group に変えた（下の表の `arm.py` は、いまは move_group に頼む形）

2026-11-02 時点で実装済みだったのは、**単一マーカの追従**と**四隅の画素座標の配信**まで。
パッケージは `ros2_ws_main/src/` の下に 2 つ。

| パッケージ | 役割 |
|---|---|
| `crane_x7_aruco_pick` | 追従ノードと四隅配信ノード（ament_python） |
| `crane_x7_aruco_msgs` | 四隅を渡すメッセージ定義（ament_cmake） |

| ファイル | 役割 |
|---|---|
| `crane_x7_aruco_pick/marker_tf.py` | TF の取得と鮮度判定。MoveIt 非依存で単体デバッグできる |
| `crane_x7_aruco_pick/arm.py` | MoveItPy のラッパ。名前付き姿勢 / 関節角 / 位置姿勢 / グリッパ |
| `crane_x7_aruco_pick/follow_marker.py` | 追従ノード。マーカの法線に正対する。計画に失敗したら待機する |
| `crane_x7_aruco_pick/marker_corners.py` | 画像上の四隅を画素座標で配信する（画像加工側へのインターフェース） |
| `launch/follow_marker.launch.py` | 実機用 |
| `launch/sim_follow.launch.py` | 模擬用（`use_mock_components` + 偽 TF） |
| `config/pick.rviz` | RViz 設定。Camera 表示を外してある（後述） |

四隅マーカでの紙面追従は未着手。[plan.md](plan.md) を参照。

## 動かし方

起動コマンドと launch 引数はリポジトリ直下の [README.md](../README.md)
「実行（コンテナ内）」にまとめてある。

## 画像加工側へのインターフェース

`marker_corners` ノードが `/aruco_corners`
（`crane_x7_aruco_msgs/ArucoCorners`）を配信する。

```
std_msgs/Header header        # 検出に使った画像のheaderそのまま
uint32 image_width
uint32 image_height
MarkerCorners[] markers       # marker_id と四隅の画素座標 Point32[4]
```

使い方:

- **`header.stamp` が同じ画像と組にして射影変換をかける。**
  stamp は元画像のものをそのまま引き継いでいる
- **`marker_id` で引き当てる。** 配列の順序は OpenCV の検出順で ID 順ではない
- **1 個も検出できないフレームでも空の配列を配信する。**
  ノードが生きていることと区別できるようにしてある
- 四隅の順序はマーカ自身の向きで見て**左上から時計回り**

姿勢推定は通していない。**平面マーカの姿勢には正対付近で反転あいまいさがある**ので、
射影変換には姿勢から投影し直した点ではなく検出した画素座標をそのまま使うほうが
正確で安定する。合成画像での実測で、既知の位置との差は 0.44 px
（サブピクセル精緻化が白黒境界を正しく置いている分）で全隅一致した。

`aruco_opencv`（姿勢と TF）とは別に検出し直している。検出条件がずれると
「TF は出るのに四隅が出ない」ことになるので、`marker_dict` は launch 引数
ひとつで両方のノードに渡している。

```bash
ros2 launch crane_x7_aruco_pick follow_marker.launch.py marker_dict:=4X4_50
```

## 踏んだ落とし穴

- **`demo.launch.py` の `use_d435`** は TF だけでなくカメラノードの起動も兼ねる。
  付け忘れるとマーカが一切検出されない（トピックの publisher が 0 になる）。
  同 launch は点群も強制的に有効化する
- **RViz の Camera 表示でデッドロックする。** `camera_example.rviz` は起動時に
  固まる（`VisualizationFrame::loadDisplayConfig` → `TransformationManager` →
  `message_filters::Signal1<Image>::removeCallback`）。重さではなく起動時の
  デッドロックで、SIGTERM も効かない。`config/pick.rviz` は Camera 表示を
  外して回避している
- **CycloneDDS の受信バッファ。** `cyclonedds.xml` が `min="10MB"` を要求するのに
  `net.core.rmem_max` が足りないと `rmw_create_node: failed to create domain` で
  落ちる。`docker/entrypoint.sh` が起動時に sysctl を当てている
- **`python3 -I` は PYTHONPATH を無視する**ので ROS のインポートが通らない
- **OpenCV は 4.6 系**なので aruco は旧 API（`Dictionary_get` /
  `DetectorParameters_create`）。4.7 以降の `cv2.aruco.ArucoDetector` は使えない
- **カメラ画像は best effort で流れる。** 購読側で
  `qos_profile_sensor_data` を使わないと接続されない

## 作図

SVG 版の図は claude.ai の非公開ページにある（筆者のみ閲覧可）。
Markdown 側に同じ内容が表と mermaid で入っているので、閲覧できなくても読める。

- 向こう向き 5 度の壁 — <https://claude.ai/artifact/89itjtv2v9TkrdYreeVqVo>
- 正対と鉛直の切り替え — <https://claude.ai/artifact/GFGvU5LhNRC9x82J3zceuL>
- 正対からの最小ずれ — <https://claude.ai/artifact/PQV16caCtwgWBptc3DnpYX>
- 紙面追従の移行計画 — <https://claude.ai/artifact/BCbyTBztB23VMcGSh7hNkn>
