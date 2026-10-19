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

## 動作確認（コンテナ内）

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
(main_envで実行)
```
ros2 run aruco_opencv create_marker 0 -p 150 -m 150 -s 0.10 -o markers.pdf
```
ローカルにコピー(ローカルで実行)
```
docker cp main_env:/workspace/markers.pdf ./aruco_marker/marker<n>/marker<n>.pdf
```

## テスト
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
