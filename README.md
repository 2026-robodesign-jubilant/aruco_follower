# Design_and_production_theory3

CRANE-X7 + RealSense D435 / ROS 2 Jazzy / Docker

## セットアップ（初回のみ）

```bash
mkdir -p ros2_ws_main/src
vcs import ros2_ws_main/src < ros2_ws_main/main.repos
docker compose build base && docker compose build main
```

### CycloneDDS のカーネル設定について

CycloneDDS が要求する大きなソケットバッファ（下限 10MB）を確保するためのカーネル設定は、
**コンテナ起動時に `docker/entrypoint.sh` が自動で適用する**ので手動設定は不要。

未適用だと画像トピックが購読側に届かないだけでなく、ノード生成自体が
`rmw_create_node: failed to create domain` で失敗する。

- 設定値: `docker/99-cyclonedds.conf`（イメージ内の `/etc/sysctl.d/` に配置される）
- CycloneDDS 本体の設定: `docker/cyclonedds.xml` を `CYCLONEDDS_URI` 経由で読み込む

`privileged: true` + `network_mode: host` のため、コンテナからホストのカーネル設定を
書き換えている。適用に失敗した場合は起動時に警告が出るので `docker logs main_env` を確認。

確認:

```bash
sysctl net.core.rmem_max    # 2147483647 になっていれば OK
```

## 起動

```bash
xhost +local:docker
docker compose up -d main
docker compose exec main bash          # 端末を増やすときも同じコマンド
```

## ワークスペースのビルド（コンテナ内・初回のみ）

```bash
rosdep update
cd /workspace/src && rosdep install -r -y -i --from-paths .
cd /workspace && colcon build --symlink-install
source /workspace/install/setup.bash
```

## 実行（コンテナ内）

端末を増やすときは `docker compose exec main bash`。
各端末で `source /workspace/install/setup.bash` を済ませておく。

### 実機で追従する

端末 1 — ロボットとカメラ:

```bash
echo 1 > /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
ros2 launch crane_x7_examples demo.launch.py \
  port_name:=/dev/ttyUSB0 use_d435:=true \
  rviz_config:=$(ros2 pkg prefix crane_x7_aruco_pick)/share/crane_x7_aruco_pick/config/pick.rviz
```

- **`use_d435:=true` を忘れるとカメラノードが起動せず、マーカが一切検出されない。**
  この引数は TF の追加とカメラノードの起動を兼ねている
- **`rviz_config` を省くと RViz が起動時に固まる。** 既定の設定に入っている
  Camera 表示がデッドロックするため（[docs/README.md](docs/README.md) 参照）

端末 2 — マーカ検出・四隅配信・追従:

```bash
ros2 launch crane_x7_aruco_pick follow_marker.launch.py dry_run:=false
```

`aruco_tracker`（姿勢と TF）、`marker_corners`（四隅の画素座標）、
`follow_marker`（追従）の 3 ノードが起動する。

| 引数 | 既定 | 意味 |
|---|---|---|
| `dry_run` | `true` | `true` のあいだは計画・実行をせず、目標座標をログに出すだけ |
| `marker_size` | `0.1125` | 印刷したマーカの黒い正方形の一辺 [m]。実物を定規で測った値を使う |
| `marker_dict` | `4X4_50` | マーカの辞書。検出する 2 ノードに同じ値が渡る |
| `marker_frame` | `marker_0` | 追従対象のマーカの TF フレーム名 |
| `hover_offset` | `0.25` | マーカ表面から法線方向に離す距離 [m] |
| `cam_base_topic` | `/camera/color/image_raw` | 画像トピック |

初回は `dry_run:=true`（既定）のまま目標座標だけ確認するのが安全。

### 四隅の画素座標を確認する

```bash
ros2 topic echo /aruco_corners --once
ros2 topic hz /aruco_corners
```

画像加工側へ渡すインターフェース。使い方は
[docs/README.md](docs/README.md) の「画像加工側へのインターフェース」。

### 実機なしで追従を確認する

```bash
ros2 launch crane_x7_aruco_pick sim_follow.launch.py
```

`use_mock_components` でアームを動かし、マーカの代わりに固定 TF を流す。
カメラは無いので `marker_corners` は起動しない。

| 引数 | 既定 | 意味 |
|---|---|---|
| `dry_run` | `false` | 模擬なのでそのまま動かす |
| `marker_x` / `marker_y` / `marker_z` | `0.30` / `0.05` / `0.05` | 偽マーカの位置 [m] |
| `marker_roll_deg` / `marker_pitch_deg` / `marker_yaw_deg` | `0.0` | 偽マーカの姿勢 [deg] |
| `use_rviz` | `true` | RViz を出すか。負荷を抑えたいときは `false` |
| `node_delay` | `10.0` | move_group の起動を待つ秒数 |

傾きを変えて可解・不可解を試す例:

```bash
# 左右に倒す → 解がある
ros2 launch crane_x7_aruco_pick sim_follow.launch.py marker_roll_deg:=20 marker_yaw_deg:=0

# 奥に倒す → 解が無く待機する
ros2 launch crane_x7_aruco_pick sim_follow.launch.py marker_roll_deg:=10 marker_yaw_deg:=60
```

**終了後に偽 TF のプロセスが残っていないか必ず確認する。**

```bash
pgrep -af "static_transform_publisher|follow_marker|move_group"
```

残っていると、実機のデバッグ中に偽の座標がもっともらしく見えてしまう。

## 動作確認（個別に起動して切り分ける）

```bash
# CRANE-X7（U2D2 接続後）
echo 1 > /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
ros2 launch crane_x7_examples example.launch.py example:='gripper_control'

# RealSense
ros2 launch realsense2_camera rs_launch.py
```


## イメージの再ビルド

```bash
docker compose build base && docker compose build main
```

`Dockerfile_base` を変更したときは必ず両方。`main` だけだと古い `crane_x7_base:jazzy` が使われる。

## 依存リポジトリの更新

```bash
vcs pull ros2_ws_main/src
vcs export --exact ros2_ws_main/src > ros2_ws_main/main.repos   # 動作確認後に固定
```

## マーカ生成

### 四隅マーカ（紙面補正用）

A4 を横に半分にした紙（210 x 148.5 mm）の四隅に 30 mm のマーカを置いた PDF。
**ホスト側で実行する**（コンテナではなく）。

```bash
python3 tools/make_corner_markers.py
```

- 出力: `aruco_marker/corner0/corner0.pdf`（A4。上半分が紙面、下半分が確認用）
- 辞書 `4X4_50`。**紙面は PDF の右側を上として使う**
- ID は使う向きで見て左上から時計回りに `2, 3, 4, 1`
  （PDF 上の配置では左上から `1, 2, 3, 4`）
- **`marker_size` には黒い正方形の一辺 `0.030` を渡す**（白余白は含めない）
- 生成時に 300 dpi へ起こして検出できるか自動で検証する

ID や寸法を変えるとき:

```bash
python3 tools/make_corner_markers.py --ids 0 1 2 3 --marker-mm 25
```

**ID 0 は避けている。** 単体追従が `marker_0` を追っているので、
四隅に 0 が混ざると `follow_marker` が隅のマーカに食いついてしまう。

**印刷したら下半分の定規が実測 100 mm か必ず確認する。**
プリンタの自動縮小が効いていると全部ずれる。
結果は `aruco_marker/corner0/corner0_description.txt` に追記しておく。

四隅が画角に入る最小距離（D435 カラー 69.4x42.5 deg 公称）:

| カメラから見た紙の向き | 最小距離 | 余裕 20% |
|---|---|---|
| 210 mm 側を画像の**広いほう**に合わせる | 0.151 m | 0.18 m |
| 210 mm 側を画像の**狭いほう**に合わせる | 0.230 m | 0.28 m |

`hover_offset` の既定 0.25 m は前者なら余裕がある。**向きで倍近く変わる。**
これはカメラの構図の話で、上の「紙面の上」とは別（射影変換で読む向きには直せる）。

### 単体マーカ

(main_envで実行)
```
ros2 run aruco_opencv create_marker 0 -p 150 -m 150 -s 0.10 -o markers.pdf
```
ローカルにコピー(ローカルで実行)
```
docker cp main_env:/workspace/markers.pdf ./aruco_marker/marker<n>/marker<n>.pdf
```

### カメラとマーカ検出を個別に確認する
realsenseの起動
```
ros2 launch realsense2_camera rs_launch.py
```
画像が流れているか確認（Hz が出なければ上記のホスト側カーネル設定を確認）
```
ros2 topic hz /camera/camera/color/image_raw
```
ros2_aruco_opencvの起動
`marker_size` は印刷したマーカの黒い正方形の一辺 [m]。`create_marker -s` は余白込みの一辺なので、黒い部分はその 75%（例: 余白込み 150mm 印刷 → 0.1125）。実物を定規で測った値を使うこと。
```
ros2 run aruco_opencv aruco_tracker_autostart --ros-args -p cam_base_topic:=/camera/camera/color/image_raw -p marker_size:=0.1125
```
確認
```
ros2 topic echo /aruco_detections
```
