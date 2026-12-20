# aruco_follower

CRANE-X7 + RealSense D435 / ROS 2 Jazzy / Docker

ロボット設計製作論 2026 チーム Jubilant の、ArUco マーカを追従するパッケージです。
CRANE-X7 の手先に付けた D435 で ArUco マーカを見つけ、マーカ（または、四隅にマーカを印刷した紙の中心）にカメラを正対させます。

| 使えるもの | 読むところ |
|---|---|
| マーカを追従するノード（単体で試す版） | 下の「[実機で追従する](#実機で追従する)」「[実機なしで追従を確認する](#実機なしで追従を確認する)」 |
| チームの BT から呼ぶアームのスキル（`follow_marker`・`watch_pose`・`home_pose`・`motion_<名前>`） | 下の「[BT から呼ぶ（アームのスキルサーバ）](#bt-から呼ぶアームのスキルサーバ)」 |
| 四隅マーカの紙（カード）の中心へ正対する設定 | 下の「[カード（四隅マーカ 4 個）の中心へ正対する](#カード四隅マーカ-4-個の中心へ正対する)」 |
| マーカの PDF と、作るスクリプト | 下の「[マーカ生成](#マーカ生成)」、`aruco_marker/`、`tools/` |
| どの姿勢なら届くか（IK の解があるか）、四隅が画角に入る距離の測定結果 | [docs/findings.md](docs/findings.md) |

チーム全体の動かし方は [robodesign2026_jubilant](https://github.com/2026-robodesign-jubilant/robodesign2026_jubilant) の README にあります。
チームのワークスペースで使うときは、下のセットアップ（このリポジトリの `main.repos` と Docker）ではなく、そちらの手順に従います。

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

- **`latency_timer` を 1 にしないと 200 Hz の制御ループが間に合わない。**
  既定の 16 だと読み取りに 11〜14 ms かかり、関節値が壊れることがある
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
**初回は `dry_run:=true`（既定）のまま目標座標だけ確認するのが安全。**

#### 引数 — 何を検出するか

| 引数 | 既定 | 意味 |
|---|---|---|
| `marker_size` | `0.1125` | 印刷したマーカの**黒い正方形の一辺** [m]。白余白は含めない。実物を定規で測った値を使う。四隅マーカ（30 mm）なら `0.030` |
| `marker_dict` | `4X4_50` | マーカの辞書。`aruco_tracker` と `marker_corners` の両方に同じ値が渡るので、ここだけ変えれば検出条件がずれない |
| `marker_frame` | `marker_0` | 追従対象のマーカの TF フレーム名。四隅マーカは ID 1〜4 なので `marker_1` などに変える |
| `cam_base_topic` | `/camera/color/image_raw` | 画像トピック。`rs_launch.py` を単独起動したときは `/camera/camera/color/image_raw` |

#### 引数 — どこから見るか

理想は「マーカの法線上、`hover_offset` 離れた点から正対する」こと。
そこに解が無いときは、**法線からのずれ角 θ と距離の差が小さい順に候補を試し、
IK の解がある最初の 1 つに計画を投げる**。どの候補でもカメラはマーカを向くので、
マーカは常に画像の中心に残る。

| 引数 | 既定 | 意味 |
|---|---|---|
| `hover_offset` | `0.25` | マーカ表面から法線方向に離す距離 [m]。近すぎると四隅が画角から外れる |
| `cost_mode` | `weighted` | 理想から譲る優先順。下表参照 |
| `max_tilt_deg` | `40.0` | 法線から何 deg までずれてよいか。`0` にすると正対のみ試す |
| `tilt_step_deg` | `5.0` | ずれ角の刻み [deg]。細かくすると候補が増えるが IK は 1 回 5 ms なので実害は小さい |
| `distance_tolerance` | `0.0` | 距離を譲る幅 [m]。`0` なら距離は動かさない |
| `distance_cost_per_m` | `100.0` | `weighted` の交換レート [deg/m]。`100` なら 1 cm 譲る ≒ 1 deg 譲る |

`cost_mode` の 3 つ:

| 値 | 並べ方 |
|---|---|
| `weighted` | `θ + distance_cost_per_m × 距離差` で比べる。重みで下 2 つの間を連続的に動く |
| `angle_first` | θ を優先。同じ θ の中で距離差を使い切る |
| `distance_first` | 距離差を優先。同じ距離の中で θ を使い切る |

**`distance_tolerance` が `0`（既定）だと 3 つとも同じ挙動になる。**
距離を譲らないので θ 順にしかならない。比較するときは必ず設定する。

#### 引数 — 実行の制御

| 引数 | 既定 | 意味 |
|---|---|---|
| `dry_run` | `true` | `true` のあいだは計画・実行をせず、目標座標をログに出すだけ |
| `use_sim_time` | `false` | 模擬時刻を使うか |

#### launch に出していないパラメータ

ノードには他にも 16 個ある。必要なら `--ros-args -p` で直接渡す。

```bash
ros2 run crane_x7_aruco_pick follow_marker --ros-args -p rotate_threshold:=15.0
```

| パラメータ | 既定 | 意味 |
|---|---|---|
| `base_frame` | `base_link` | 目標を表す座標系 |
| `max_age` | `1.0` | これより古い TF は使わない [s]。マーカを見失ったら動かないようにする |
| `control_period` | `1.0` | 追従判定の周期 [s] |
| `move_threshold` / `rotate_threshold` | `0.02` / `10.0` | 目標がこれ以上変わったときだけ再計画する [m] / [deg] |
| `approach_yaw` | `-90.0` | 手先を光軸まわりに回す量 [deg] |
| `distance_step` | `0.02` | 距離を譲るときの刻み [m] |
| `ik_timeout` | `0.005` | IK 1 回あたりの制限時間 [s]。境界付近の結果を安定させたいときは上げる |
| `min_radius` / `max_radius` | `0.15` / `0.45` | 作業領域の半径 [m]。範囲外の候補は棄却する |
| `min_z` / `max_z` | `0.10` / `0.45` | 作業領域の高さ [m]。`min_z` は机に突っ込まないための下限 |
| `watch_pose` | 既定の待機姿勢 | 追従開始前の関節角 [deg]。壁のマーカを見るときは差し替える |
| `planning_time` | `2.0` | 計画の制限時間 [s] |
| `velocity_scale` / `acceleration_scale` | `0.2` / `0.2` | 速度・加速度の倍率 |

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
カメラは無いので `marker_corners` は起動しない。move_group（と RViz）も一緒に起動する。

視点の決め方の引数（`cost_mode` `max_tilt_deg` `tilt_step_deg`
`distance_tolerance` `distance_cost_per_m`）は実機用と同じものが使える。
加えて次が指定できる。

| 引数 | 既定 | 意味 |
|---|---|---|
| `marker_x` / `marker_y` / `marker_z` | `0.30` / `0.05` / `0.05` | 偽マーカの位置 [m] |
| `marker_roll_deg` / `marker_pitch_deg` / `marker_yaw_deg` | `0.0` | 偽マーカの姿勢 [deg] |
| `marker_frame` | `marker_0` | 偽マーカのフレーム名 |
| `dry_run` | `false` | 模擬なのでそのまま動かす |
| `hover_offset` | `0.25` | マーカから離す距離 [m] |
| `move_threshold` / `rotate_threshold` | `0.02` / `10.0` | 再計画の閾値 [m] / [deg] |
| `planning_time` / `velocity_scale` | `2.0` / `0.2` | 計画の制限時間 [s] と速度倍率 |
| `ik_timeout` | `0.005` | IK 1 回あたりの制限時間 [s] |
| `use_rviz` | `true` | RViz を出すか。負荷を抑えたいときは `false`（move_group は常に起動する） |
| `node_delay` | `10.0` | move_group の起動を待つ秒数 |

傾きを変えて試す例:

```bash
# 左右に倒す → 正対できる
ros2 launch crane_x7_aruco_pick sim_follow.launch.py marker_roll_deg:=20 marker_yaw_deg:=0

# 奥に倒す → 正対できないので 10deg ほど譲って追従する
ros2 launch crane_x7_aruco_pick sim_follow.launch.py marker_roll_deg:=10 marker_yaw_deg:=60
```

3 つの `cost_mode` を比べる例（距離も譲ってよい設定にする）:

```bash
ros2 launch crane_x7_aruco_pick sim_follow.launch.py \
  marker_roll_deg:=30 marker_yaw_deg:=60 \
  distance_tolerance:=0.06 cost_mode:=angle_first use_rviz:=false
```

この条件での実測。`角度優先`は角度を取り距離を捨て、`距離優先`はその逆になる。

| `cost_mode` | 選んだ視点 |
|---|---|
| `angle_first` | θ=10°、距離 0.190 m |
| `distance_first` | θ=25°、距離 0.250 m |
| `weighted` | θ=15°、距離 0.190 m |

**終了後に偽 TF のプロセスが残っていないか必ず確認する。**

```bash
pgrep -af "static_transform_publisher|follow_marker|move_group"
```

残っていると、実機のデバッグ中に偽の座標がもっともらしく見えてしまう。

### BT から呼ぶ（アームのスキルサーバ）

BT（[manipulator_BehaviorTreeController](https://github.com/2026-robodesign-jubilant/manipulator_BehaviorTreeController)
の `bt_executor`）から使うときは、`follow_marker` の代わりに `arm_skill_server` を起動する。
`follow_marker` は単体で試すための版としてそのまま残してある。動作の中身は両方で共有している。

`arm_skill_server` は次のスキルを提供する（`manipulator_bt_py` の `SkillServer`）。木からは
`<RunSkill action_name="スキル名"/>` で呼ぶ。goal は空なので、設定はノードのパラメータで渡す。

| スキル名 | やること | 主なパラメータ |
|---|---|---|
| `follow_marker` | マーカの正面へ正対し、`settle_time` 秒動かずに済んだら成功。見失う（`lost_timeout`）・どの視点にも動けない（`no_candidate_timeout`）・時間切れ（`timeout`）で失敗 | `marker_frame`、`settle_time`（1.5）、`lost_timeout`（3.0）、`timeout`（30.0、0 で無制限） |
| `watch_pose` | 待機姿勢（`watch_pose` の関節角）へ移動 | `watch_pose` |
| `home_pose` | SRDF の名前つき姿勢 `home` へ移動 | ― |
| `motion_tired`、`motion_look_around` | [config/motions.yaml](ros2_ws_main/src/crane_x7_aruco_pick/config/motions.yaml) の決まった動きを再生（動きを足すと `motion_<名前>` が増える） | `motion_intensity`（0〜1） |

視点の選び方のパラメータ（`hover_offset`、`cost_mode` など）は `follow_marker` と同じ。

**`follow_marker` と `arm_skill_server` は同時に起動しないこと**（どちらも同じアームを動かす）。
`arm_skill_server` の中でも、アームを動かすスキルは1つずつ実行する。BT に割り込まれたら
（goal を取り消されたら）アームをその場で止める。

#### アームの動かし方（move_group）

経路の計画・実行・IK の確認・衝突の確認は、すべて move_group（1 つ）に頼む（`arm.py` の `ArmController`）。
周りの状況（障害物・手に持っている物）と MoveIt の設定を、チームの全スキル（stamp など）と共有するため。
MoveItPy は使わない。move_group は、実機では `demo.launch.py`（チームでは `jubilant_bringup` の `robot.launch.py`）が、
実機なしでは `sim_*.launch.py` が起動する。

| やること | move_group の口 |
|---|---|
| 計画して実行（関節角・名前つき姿勢・ポーズ・グリッパ） | `/move_action`（MoveGroup アクション。C++ の `MoveGroupInterface::move()` と同じ経路） |
| 決まった動き（計画しない軌道） | `/execute_trajectory` |
| 名前つき姿勢（`home` など）の関節角 | `/robot_description_semantic`（SRDF） |
| 視点の候補に IK の解があるか | `/compute_ik`（1 回 `ik_timeout`） |
| 決まった動きの経路の干渉 | `/check_state_validity`（2° 刻みで 1 姿勢ずつ） |

取り消すと、送っている goal を取り消し、`/trajectory_execution_event` に `stop` を送って実行中の軌道を止める
（`MoveGroupInterface::stop()` と同じ）。`/execute_trajectory` は goal を取り消しても軌道を止めないため。
計画の途中で取り消すと、アームは動かないが、計画が終わるまで（最大 `planning_time`）返らない。

シミュレーションで測った時間の目安: 正対の 1 回の判断（IK の確認 2〜5 回）は 11〜48 ms、
決まった動きの干渉の確認（31〜51 姿勢）は 59〜290 ms。

```bash
# 実機（別端末で demo.launch.py を use_d435:=true で起動済み）
ros2 launch crane_x7_aruco_pick arm_skill_server.launch.py

# 実機なし（模擬ハードウェア + 偽マーカ）
ros2 launch crane_x7_aruco_pick sim_arm_skills.launch.py

# スキルを1つだけ試す（Ctrl-C で取り消すとアームが止まる）
ros2 action send_goal /follow_marker manipulator_bt_msgs/action/RunSkill "{}" --feedback
```

木と `bt_executor` を起動する launch は、チームのリポジトリ（robodesign2026_jubilant）に置く。

#### カード（四隅マーカ 4 個）の中心へ正対する

1 枚のマーカではなく、[四隅マーカ](#四隅マーカ紙面補正用)のカードの **中心** を画像の中心に置く。
四隅のどれか 1 つを追うと、カードの角が中心に来て、カードが画角からはみ出す。

- `card_tf`（`use_card:=true` で起動）が `marker_1`〜`marker_4` の TF の位置に平面を当てはめ、
  カードの中心の TF `card_center` を出す。個々のマーカの姿勢は使わない（小さいマーカは姿勢が飛ぶため）。
  **4 個そろって新しいときだけ出す**ので、1 つでも見えなくなると `follow_marker` は「見失った」になる
- `view_link` にカメラの光学座標系を渡すと、手先ではなくカメラの光軸をカードの中心へ向ける
  （手先とカメラは数 cm ずれている）。光学座標系は URDF に無く、カメラのドライバが TF で出すので、
  最初の `follow_marker` のときに手先からのずれを TF から読む
- `view_link` を光学座標系にするときは `approach_yaw:=90.0` にする。光学座標系の x は手先の x と逆向きで、
  手先で狙うときの -90 と同じ手首の向きになる（0 と -90 は、机の上のカードに対して IK の解が無かった）

| 引数（arm_skill_server.launch.py） | カードのとき | 意味 |
|---|---|---|
| `use_card` | `true` | `card_tf` を起動する |
| `card_reference_frame` | `camera_infra1_optical_frame` | マーカの TF の親（ArUco を見るカメラの光学座標系） |
| `marker_frame` | `card_center` | `follow_marker` が正対する TF |
| `marker_size` | `0.030` | 四隅マーカの黒い正方形の一辺 |
| `view_link` | `camera_infra1_optical_frame` | 光軸を向けるカメラ。空なら手先（既定） |
| `approach_yaw` | `90.0` | 光軸まわりの回し方 |
| `cam_base_topic` | `/camera/infra1/image_rect_raw` | D435 の IR（カラーより画角が広い。IR プロジェクタは消しておく） |

```bash
# 実機なし（模擬ハードウェア + 偽のカード）
ros2 launch crane_x7_aruco_pick sim_arm_skills.launch.py use_fake_card:=true \
  marker_frame:=card_center view_link:=camera_infra1_optical_frame approach_yaw:=90.0 \
  marker_roll_deg:=20 marker_yaw_deg:=30
```

D435 を IR で起動する設定は、チームのリポジトリの `jubilant_bringup`（`robot.launch.py`）にある。

正対の判断（どの視点へ動くか）は `viewpoint.py` の `ViewpointSelector` にあり、
`follow_marker` と `arm_skill_server` で共有している。ROS にも MoveIt にも依存しないので、
`test/test_viewpoint.py` で IK を偽物にして確かめられる。

決まった動きは、計画して待機姿勢へ戻ってから、計画せずに1本の軌道で通る。
障害物を避ける経路は作らないが、動く前に経路の干渉を調べ、ぶつかるなら再生せずに abort する。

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
