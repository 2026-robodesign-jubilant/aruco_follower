# 設計ノート

CRANE-X7 + RealSense D435（手先に固定）で ArUco マーカを追従し、
最終的に四隅マーカで紙面を補正して OCR へ渡すまでの設計記録。

| ファイル | 内容 |
|---|---|
| [findings.md](findings.md) | 測定結果。どの姿勢なら IK の解があるか、四隅が画角に入る距離、測定方法 |
| [plan.md](plan.md) | 既知の問題（Issue 8 件）と作業（TODO 9 件、合格条件つき） |

## いまの状態

実装済みは**単一マーカの追従**まで（`ros2_ws_main/src/crane_x7_aruco_pick`）。

| ファイル | 役割 |
|---|---|
| `crane_x7_aruco_pick/marker_tf.py` | TF の取得と鮮度判定。MoveIt 非依存で単体デバッグできる |
| `crane_x7_aruco_pick/arm.py` | MoveItPy のラッパ。名前付き姿勢 / 関節角 / 位置姿勢 / グリッパ |
| `crane_x7_aruco_pick/follow_marker.py` | 追従ノード。マーカの法線に正対する。計画に失敗したら待機する |
| `launch/follow_marker.launch.py` | 実機用 |
| `launch/sim_follow.launch.py` | 模擬用（`use_mock_components` + 偽 TF） |
| `config/pick.rviz` | RViz 設定。Camera 表示を外してある（後述） |

四隅マーカでの紙面追従は未着手。[plan.md](plan.md) を参照。

## 動かし方

実機:

```bash
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0 use_d435:=true
ros2 launch crane_x7_aruco_pick follow_marker.launch.py dry_run:=false
```

実機なしで通し確認:

```bash
ros2 launch crane_x7_aruco_pick sim_follow.launch.py \
  marker_roll_deg:=10 marker_yaw_deg:=60 dry_run:=false use_rviz:=false
```

模擬用 launch は偽の TF を `static_transform_publisher` で出すので、
**終了後にプロセスが残っていないか必ず確認する**。残っていると、実機の
デバッグ中に偽の座標がもっともらしく見えてしまう。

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

## 作図

SVG 版の図は claude.ai の非公開ページにある（筆者のみ閲覧可）。
Markdown 側に同じ内容が表と mermaid で入っているので、閲覧できなくても読める。

- 向こう向き 5 度の壁 — <https://claude.ai/artifact/89itjtv2v9TkrdYreeVqVo>
- 正対と鉛直の切り替え — <https://claude.ai/artifact/GFGvU5LhNRC9x82J3zceuL>
- 正対からの最小ずれ — <https://claude.ai/artifact/PQV16caCtwgWBptc3DnpYX>
- 紙面追従の移行計画 — <https://claude.ai/artifact/BCbyTBztB23VMcGSh7hNkn>
