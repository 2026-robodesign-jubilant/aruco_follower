# Design_and_production_theory3

CRANE-X7 + RealSense D435 / ROS 2 Jazzy / Docker

## セットアップ（初回のみ）

```bash
mkdir -p ros2_ws_main/src
vcs import ros2_ws_main/src < ros2_ws_main/main.repos
docker compose build base && docker compose build main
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