# smabo-ros

*[English](./README_en.md) / 日本語*

<p align="center">
  <img src="docs/images/real.gif" alt="地図を使って自分で走る smabo と、計画どおりに動くアーム" width="880"><br>
  <b>地図を作って自分で走り（Nav2）、計画した動きでアームを動かす（MoveIt 2）</b>
</p>

> **smabo（スマボ）** は、手のひらサイズのスマホロボット（スマートフォンロボット）です。手持ちのスマホが顔とセンサーになり、工具なしでブロックのように組み立てられます。
> このリポジトリは smabo の ROS 2 版（Nav2・MoveIt 2）です。使い方は [製作ガイド](https://smabo-smartphone-robot.github.io/guides/smabo-ros/)、ほかのリポジトリは [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot) を見てください。
>
> *smabo is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together without tools. This repository is the ROS 2 runtime (Nav2, MoveIt 2). Guides: [smabo-smartphone-robot.github.io](https://smabo-smartphone-robot.github.io/)*

smabo を **ROS 2 につなぐ PC 側のパッケージ一式**です。Nav2（ナビゲーション）と MoveIt 2（アームの動作計画）を使うときに加えます。

smabo の基本機能（走行・アーム・表情・発話・オドメトリ・LiDAR の表示・カメラ・音声認識・画像処理）は、
smabo-app（スマホ）と smabo-mcu だけで動きます。スマホの smabo-app が **サーバー**（:9090）になり、
マイコンとブラウザ（smabo-web）はスマホにつなぎます。

このリポジトリの `smabo_ros_bridge` は、カチャカの PC 側 ROS 2 ブリッジと同じ考え方で、
**smabo-app のサーバーにクライアントとしてつなぎ**、smabo の通信を ROS 2 のトピックに変換します。

smabo-ros は、smabo-app のサーバーにつなぐ機能拡張の実装例の 1 つでもあります。
自分の機能拡張を作るときは、テンプレートの [smabo-extension-template](https://github.com/smabo-smartphone-robot/smabo-extension-template) から始められます（Python。ROS 2 は要りません）。

## 動いている様子

**地図作成（SLAM）** — 走らせると地図が広がる（8 倍速）

![地図作成](docs/images/slam.gif)

**ナビゲーション（Nav2）** — 障害物をよけて目的地まで行く（2 倍速）

![ナビゲーション](docs/images/nav.gif)

**動作計画（MoveIt2）** — 計画した動きでアームを動かす

![動作計画](docs/images/plan.gif)

左が smabo-ros の操作画面、右が [smabo-sim](https://github.com/smabo-smartphone-robot/smabo-sim) です。

## パッケージ構成

| パッケージ | ビルドタイプ | 内容 |
|-----------|------------|------|
| `smabo_interfaces` | ament_cmake | カスタムメッセージ（smabo-app とやり取りする型は smabo-protocol の `gen.py` が生成。`/robot/state`・`/nav/state` などは smabo-ros のもの）、サービス（`GetFile.srv` = URDF / SRDF / メッシュの取得、`SaveMap.srv` など）、アクション（`Say`・`SetExpression`） |
| `smabo_ros_bridge` | ament_python | `server_bridge`（smabo-app のサーバー ⇄ ROS 2。下記「smabo-app とのつなぎ方」）。トピックの表 `protocol_gen.py`（smabo-protocol の `gen.py` が生成） |
| `smabo_ros`  | ament_python | `odom_node`（smabo-app の `/odom` を ROS の時刻に直して `/odom`+tf。`odom_source:=ros` では `/wheel_vels` から自分で計算）、`servo_trajectory_bridge`（MoveIt の FollowJointTrajectory→`/joint_trajectory`。`/joint_states` を見て、目標に着いたら成功、着かなければ失敗を返す）、`webrtc_camera_node`（smabo-app の WebRTC 映像を終端し `sensor_msgs/Image`＝`/camera/image_raw` を publish）、`robot_model_server`（URDF / SRDF / メッシュを `/smabo/get_file` で rosbridge クライアントへ提供）、`llm_tools`（Nav2 と MoveIt2 を smabo-app の LLM のツールにする） |
| `smabo_description` | ament_cmake | URDF/xacro ロボットモデル。smabo-hardware の STEP から生成したメッシュ（`scripts/split_smabo_meshes.py`）。共通の `base_link` に arm / hand / breadboard / tt_motor / neck を xacro 引数で取り付け。ロボットの構成（`robots/*.yaml`） |
| `smabo_moveit_config` | ament_cmake | MoveIt2 設定（SRDF は xacro。`arm` グループ＝`arm_joint_1..3`（位置のみの IK）、`gripper`＝`arm_joint_4`、`head`＝`head_pan`（`mount:=neck` 時）） |
| `smabo_navigation` | ament_cmake | Nav2 設定（costmap は `/scan`、AMCL/SLAM、プレースホルダ地図）。`nav_manager`（SLAM↔AMCL 切替・地図保存）は `smabo_ros` |
| `smabo_bringup` | ament_cmake | 起動 launch。`bringup.launch.py`（core: server_bridge＋rosbridge＋odom＋RSP＋camera＋robot_manager）・`nav.launch.py`（Nav2）・`plan.launch.py`（MoveIt2）と Docker 連携 |
| `web/`（colcon の対象外） | Vite＋React | smabo-ros の操作画面（Navigation・Motion Plan）。Docker のイメージを作るときにビルドし、`smabo_ros` の `ui_server` が `:9091` で配る |

> 現状は **ビルド可能な雛形（scaffold）**です。sim/単体で起動確認できる状態までを対象とし、
> 実機での地図作成・Nav2/MoveIt のゲイン調整は次のステップです。

## システム構成（トポロジ）

```mermaid
flowchart TB
  esp["🔌 smabo-mcu"] <-->|WebSocket| server
  web["🖥️ smabo-web"] <-->|WebSocket| server
  server["📱 smabo-app のサーバー（スマホ :9090）"]
  subgraph ros["🤖 smabo-ros（PC・ROS 2）"]
    subgraph core["core コンテナ（いつも）"]
      hb["server_bridge<br/>smabo_ros_bridge"]
      odom["odom_node<br/>smabo-app の /odom → ROS の時刻 (+tf)<br/>odom_source:=ros: /wheel_vels から計算"]
      cam["webrtc_camera_node<br/>→ /camera/image_raw"]
      sm["robot_manager<br/>nav・plan の開始・停止<br/>/robot/state"]
      rb["rosbridge_suite :9090"]
      ui["ui_server :9091<br/>smabo-ros の操作画面"]
    end
    subgraph navc["nav コンテナ（いつも）"]
      nav["stack_runner → 開始されたら<br/>Nav2 + SLAM / AMCL<br/>/odom + /scan → /cmd_vel"]
    end
    subgraph planc["plan コンテナ（いつも）"]
      plan["stack_runner → 開始されたら<br/>MoveIt2 → servo_trajectory_bridge<br/>→ /joint_trajectory"]
    end
    hb --> odom
  end
  server <-->|"WebSocket"| hb
  server -.->|"カメラ映像（WebRTC）"| cam
  classDef here fill:#fde7c8,stroke:#d9822b,stroke-width:3px,color:#222
  class ros here
```

- ロボットのトピック（`/scan`・`/wheel_vels`・`/joint_states`・`/imu/data` など）は、smabo-app から
  `server_bridge` を通って ROS 2 に入ります。ROS 2 が出す `/cmd_vel`・`/joint_trajectory` などは、
  `server_bridge` が smabo-app へ送り、smabo-app がマイコンなどへ届けます。
- ナビゲーションと動作計画の操作は、smabo-ros が自分で配る画面（`http://<PC>:9091/`、`web/`）で行います。
  地図・コストマップ・TF・アクションなど ROS 2 のものを扱うので、画面は同じ PC の rosbridge に直接つなぎます。
  smabo-web は smabo 本体（smabo-app・smabo-mcu）の画面で、ROS のことは知りません。smabo-web の
  接続確認にある、つながっているものの一覧では、`server_bridge` がつながっているかを確かめられます。
- 画像処理（顔・色・ArUco・QR と追従）と音声認識はスマホ（smabo-app）が行います。
  自分で ROS 2 のノードを書いて画像や音声を扱うための経路として、次の 2 つを残しています。
  - カメラ: `webrtc_camera_node` が `/camera/image_raw`（`sensor_msgs/Image`）と `/camera/camera_info`（`sensor_msgs/CameraInfo`）を出します。
  - 音声: smabo-app の設定（音声）「外部に送信するデータ」で「音声データ」を選ぶと、話した言葉を録音して
    `/speech/audio`（`smabo_interfaces/SpeechAudio`、WAV）で送ります（スマホで音声認識をするときは、Android 13 以上だけです）。

> **カメラ映像は WebSocket を通しません。** smabo-app と `webrtc_camera_node` が WebRTC で直接つながり、
> フレームを `sensor_msgs/Image`（`/camera/image_raw`）として DDS に流します。シグナリング
> （`/webrtc/offer`・`/webrtc/answer`・`/webrtc/ice_candidate`）だけが小さいメッセージとして smabo-app と
> `server_bridge` を通ります。

smabo-ros は、いつも smabo-app を通してロボットにつなぎます。`server_url` を空にすると `server_bridge` は起動せず、
ロボットのトピックは ROS 2 に入りません。

### トピック対応表

`server_bridge` は、smabo-app から受けたトピックを、そのままの名前（`/scan`・`/imu/data` など）で ROS 2 に
publish します。マイコンとスマホが付けた時刻は、ROS の時刻に直してから出します（`smabo_ros_bridge/clock_sync.py`）。
smabo-ros の操作画面も、rosbridge にそのままの名前で送ります。

| トピック | 送るもの | 処理 |
|---|---|---|
| `/wheel_vels` | マイコン | 車輪の速さ。`odom_source:=ros` のとき `odom_node` が積分 → `/odom` |
| `/server/odom` | smabo-app | smabo-app が計算した `/odom`。`odom_node` が ROS の時刻に直して `/odom` と TF を出します |
| `/scan` | マイコン | Nav2 costmap・SLAM の入力（LD06 はマイコン直結）。時刻を ROS の時刻に直す |
| `/joint_states` | マイコン | RSP / MoveIt の現在状態。時刻を ROS の時刻に直す |
| `/joint_info` | smabo-app | 関節の一覧（名前・範囲・有効かなど）。`robot_manager` が、取り込んだアームの関節と合っているかを見る。latched |
| `/mobile_robot_info` | smabo-app | 移動ロボットの情報（走れるか・速さの上限・車輪の間隔など）。`odom_source:=ros` のとき `odom_node` が読む。latched |
| `/imu/data` | smabo-app | スマホの IMU（100 Hz）。時刻を ROS の時刻に直す |
| `/initialpose` | smabo-ros の操作画面（rosbridge） | AMCL の初期姿勢 |
| `/joint_trajectory` | smabo-ros の操作画面（rosbridge）、MoveIt | サーボ直接指令（trajectory_msgs/JointTrajectory） |
| `/observed/cmd_vel` など | smabo-web・smabo-app など | サーバーから読んだロボットと app への指令（誰が送ったものでも。見るだけで、ロボットは従わない） |

トピックの表は `smabo_ros_bridge.protocol_gen`（smabo-protocol の `gen.py` が生成）にまとめています。

### smabo-app とのつなぎ方（server_bridge）

| 向き | トピック |
|---|---|
| smabo-app → ROS 2 | `/scan`・`/wheel_vels`・`/joint_states`・`/config`（マイコン）、`/joint_info`・`/mobile_robot_info`・`/imu/data`・`/gps/fix`・`/webrtc/offer`・`/webrtc/ice_candidate`（smabo-app）。smabo-app の設定「外部に送信するデータ」で選んだもの: `/speech_to_text`（認識した文字）または `/speech/audio`（音声データ）、`/vision/detections`・`/vision/markers`（画像処理の結果） |
| ROS 2 → smabo-app | `/cmd_vel`・`/joint_trajectory`・`/robot_face/expression`・`/robot_face/look_at`・`/speech/say`・`/speech_to_text`・`/webrtc/answer` |
| アクション | `/smabo/say`（`smabo_interfaces/action/Say`）・`/smabo/set_expression`（`SetExpression`）。スマホが話し終えた・表情を変えたなどの結果が返ります |
| サービス | `/smabo/mcu/get_config`・`/smabo/mcu/set_config`・`/smabo/mcu/set_mode`・`/smabo/phone/get_config`・`/smabo/phone/set_config`（設定。smabo-app の `/devices/…` を通ります） |

| パラメータ | 既定 | 説明 |
|---|---|---|
| `server_url` | （空） | `ws://<スマホのアドレス>:9090`。smabo-app の設定画面にアドレスが出ます |
| `retry_s` | `2.0` | つながらないとき、次に試すまでの秒数 |

つながらないとき・切れたときは、`retry_s` ごとにつなぎ直します。

`/speech_to_text` は両方向に流れます。smabo-app から届いて ROS 2 に出した文字が戻ってきたものは、
`server_bridge` が送り返しません（2 秒以内に届いた同じ内容。`routing.EchoGuard`）。

```bash
ros2 launch smabo_ros_bridge bridge.launch.py server_url:=ws://192.168.1.20:9090
```


## Docker で起動（推奨）

ROS 2 Jazzy・Nav2・MoveIt2・rosbridge を含む環境を Docker で用意します。コンテナは **core**・**nav**（Nav2）・
**plan**（MoveIt2）の 3 つに分かれていて、どれも起動したままです。

```bash
cd ~/github/smabo-repos/smabo-ros
docker compose build
SMABO_SERVER_URL=ws://192.168.1.20:9090 docker compose up
```

`SMABO_SERVER_URL` は smabo-app のサーバーです（アドレスは smabo-app の設定画面に出ます）。
Nav2・MoveIt2 は、smabo-ros の操作画面の Navigation / Motion Plan タブで、それぞれ別々に開始・停止します
（「Nav2 を開始」「MoveIt を開始」）。片方だけでも、両方同時にでも動かせます（下記「ロボットのモデルとコンテナ」）。

| 環境変数 | 既定 | 説明 |
|---|---|---|
| `SMABO_ROBOT` | `base` | 起動したときのモデル。このモデルにある機能は、起動してすぐ動きます |
| `SMABO_NAV_ROBOT` | `mobile` | ナビゲーションで使うモデル（画面からも変えられます） |
| `SMABO_PLAN_ROBOT` | `arm` | 動作計画で使うモデル（画面からも変えられます） |

```bash
# ナビゲーションだけ使う（plan のコンテナを起動しない）
SMABO_SERVER_URL=ws://192.168.1.20:9090 docker compose up core nav

# 動作計画だけ、sim で（実機なし。servo_trajectory_bridge が /joint_states を疑似配信）
SMABO_ROBOT=arm SMABO_PLAN_SIM=true docker compose up core plan

# 保存済みの地図で、起動してすぐナビゲーション
SMABO_ROBOT=mobile SMABO_MAP=room_1 SMABO_SERVER_URL=ws://192.168.1.20:9090 docker compose up

# 使うコンテナだけビルドする
docker compose build core nav
```

SLAM・ナビゲーションの開始と切り替えは、smabo-ros の操作画面の Navigation タブから行います（下記「地図作成からナビゲーションまで」）。
ノードを追加・更新した後は `docker compose build` でイメージを作り直してください。

ホストネットワークで、rosbridge（`:9090`）と smabo-ros の操作画面（`:9091`）を公開します。
画面は、ブラウザで `http://<この PC のアドレス>:9091/` を開きます（この PC では `http://localhost:9091/`）。画面は自分を配った PC の rosbridge（`:9090`）につなぐので、アドレスの入力は要りません。

この PC を mDNS で `smabo-ros.local` としても出します（`mdns` ノード、引数 `use_mdns`・`mdns_name`。なくても使えます）。
Docker Desktop（Mac / Windows）ではコンテナのマルチキャストが LAN に届かないため、名前を使いたいときは Mac で次を動かします。

```bash
tools/announce_mdns.sh
```

### bringup の引数

| 引数 | 既定 | 説明 |
|---|---|---|
| `robot` | `$SMABO_ROBOT` → `base` | 起動したときのロボットのモデル（下記「ロボットのモデルとコンテナ」）。このモデルにある機能は、起動してすぐ動きます |
| `odom_source` | `app` | 車輪のオドメトリをどこで計算するか。`app`（smabo-app の `/odom` を使う）／ `ros`（`/wheel_vels` から smabo-ros で計算する。上の「オドメトリ」を参照） |
| `server_url` | `$SMABO_SERVER_URL` →（空） | smabo-app のサーバー（`ws://<スマホ>:9090`）。空なら `server_bridge` を起動しません |
| `use_camera` / `use_rosbridge` | `true` | `webrtc_camera_node`・rosbridge の起動可否 |
| `rosbridge_port` | `9090` | rosbridge のポート |
| `use_ui` | `true` | smabo-ros の操作画面（`ui_server`）を配る（rosbridge を起動するときだけ） |
| `ui_port` | `9091` | 画面のポート（`http://<PC のアドレス>:<ui_port>/`） |
| `use_mdns` | `true` | この PC を `<mdns_name>.local` として mDNS で出す。Docker Desktop では `tools/announce_mdns.sh` を使う |
| `mdns_name` | `smabo-ros` | mDNS で出す名前 |

`nav.launch.py` と `plan.launch.py` の引数（Docker では、nav・plan のコンテナの `stack_runner` が、その機能で使うモデルを `robot` に渡して起動します）:

| launch | 引数 | 既定 | 説明 |
|---|---|---|---|
| `nav.launch.py` | `robot` | `$SMABO_ROBOT` → `base` | 台車（`mount: dg01d_e`）がないモデルなら、そう出して終了します |
| | `map` | `$SMABO_MAP` →（空） | 起動してすぐナビゲーションする地図（yaml のパス、または保存済み地図の名前）。空なら何も始めず、操作画面の Start SLAM / Start Navigation を待ちます。Docker では、nav のコンテナで最初に起動したときだけ使います |
| | `slam` | `false` | `true` で起動してすぐ SLAM（地図作成）を始める |
| | `maps_dir` | `$SMABO_MAPS_DIR` → `~/smabo-maps` | 地図の保存先（Docker ではホストの `~/smabo-maps` をマウント） |
| | `slam_backend` | `cartographer` | `slam_toolbox` にもできます |
| `plan.launch.py` | `robot` | `$SMABO_ROBOT` → `base` | アームがないモデルなら、そう出して終了します |
| | `sim` | `$SMABO_PLAN_SIM` → `false` | アームを疑似化（`servo_trajectory_bridge` が `/joint_states` を配信） |

## ロボットモデル

`smabo_description/urdf/smabo.urdf.xacro` を xacro 引数で構成します（`description.launch.py`・
`move_group.launch.py` も同じ引数を受け取ります。`bringup.launch.py`・`plan.launch.py` は、ロボットの構成から
この引数を作ります）。

```bash
xacro smabo.urdf.xacro arm:=false hand:=true breadboard:=true mount:=neck
```

| モジュール | xacro | 主なリンク / 関節 |
|---|---|---|
| base（共通） | `smabo_base.xacro` | `base_link`（ベースの箱の底面中央、x＝前） |
| breadboard | `smabo_base.xacro` | `breadboard_link`（fixed） |
| arm | `smabo_arm.xacro` | `arm_base_link` → `arm_joint_1`〜`3` → `arm_tool0`、グリッパ `arm_joint_4`（−90° 閉〜＋90° 開） |
| hand | `smabo_hand.xacro` | `hand_mount_link`、`left_hand` / `right_hand`（＋で前へ上がる） |
| tt_motor | `smabo_tt_motor.xacro` | `chassis_link`、`left/right_wheel_joint`（半径 0.030 m、間隔 0.130 m） |
| dg01d_e | `smabo_dg01d_e.xacro` | `chassis_link`、`left/right_wheel_joint`（半径 0.030 m、間隔 0.128 m）、`lidar_mount_link`、`laser`（LD19 のスキャン面、`base_link` の上 0.1333 m） |
| neck | `smabo_neck.xacro` | `pan_stand_link`（根）→ `head_pan` → `pan_link` → `base_link` |

SG90・MG996R・TT モータ・DG01D-E・車輪・キャスター・LD19 は STEP に無いため、簡易形状でメッシュに含めています。
メッシュの再生成は `python3 smabo_description/scripts/split_smabo_meshes.py smabo_description/meshes`。

## ローカル（ネイティブ ROS 2）で起動

ROS 2 Jazzy（Ubuntu 24.04）がインストール済みなら、付属スクリプトで odom 単体を起動できます。
フルスタックは上記 Docker を推奨します。

```bash
rosdep install -y -i --from-paths .   # 必要なパッケージを入れる（package.xml のとおり）
./build.sh        # ワークスペース作成＋リンク＋colcon build（全パッケージ）
source ~/smabo_ws/install/setup.bash

SMABO_ROBOT=mobile ros2 launch smabo_bringup bringup.launch.py server_url:=ws://192.168.1.20:9090   # core
SMABO_ROBOT=mobile ros2 launch smabo_bringup nav.launch.py      # 別の端末で。アームなら plan.launch.py
ros2 launch smabo_ros odom.launch.py             # odom 単体
ros2 launch smabo_ros camera.launch.py           # カメラ（/camera/image_raw）だけ
```

## カメラと音声（自分のノード用）

画像処理（顔・色・ArUco・QR と追従）と音声認識は smabo-app が行います。ROS 2 側に残しているのは、
自分のノードで画像や音声を扱うための入口です。

| ノード / トピック | 入力 | 出力 |
|---|---|---|
| `webrtc_camera_node` | WebRTC 映像（smabo-app。シグナリングは `/webrtc/*`） | `sensor_msgs/Image`（`/camera/image_raw`、bgr8）、`sensor_msgs/CameraInfo`（`/camera/camera_info`） |
| `/speech/audio` | smabo-app の設定（音声）「外部に送信するデータ」で「音声データ」を選んだとき、話した言葉の録音 | `smabo_interfaces/SpeechAudio`（WAV）。認識した文字を `/speech_to_text` に publish すると、smabo-app 経由で smabo-web に届きます |

#### 音声認識のノードを作る

smabo-web の「設定」タブの「スマホ (smabo-app)」→「音声」で、音声認識をする場所を「機能拡張に送る」にすると、話した言葉の録音が `/speech/audio` に `id` 付きで届きます。
文字にして、**同じ `id` を付けて** `/speech_to_text` に publish すると、smabo-web に表示され、LLM がオンなら LLM にも渡ります（60 秒以内の 1 回だけ）。
LLM がオフでも使えます。LLM にはサーバーが渡すので、`/llm/prompt` に送り直さないでください。

```python
from smabo_interfaces.msg import SpeechAudio, SpeechText

def heard(m: SpeechAudio):
    text = recognize(bytes(m.data))          # 自分の音声認識（WAV、16 kHz、モノラル）
    pub.publish(SpeechText(id=m.id, data=text))

pub = node.create_publisher(SpeechText, "/speech_to_text", 10)
node.create_subscription(SpeechAudio, "/speech/audio", heard, 10)
```

- 失敗したときは `error` に理由を入れて返すと、smabo-web に表示し、LLM がオンなら smabo も話して知らせます
- `id` が空の録音は、知らせるだけのものです（サーバーは返事を待っていません）
- 音声認識をするノードは、smabo-ros にはまだ入っていません

`webrtc_camera_node` の `capture_fps`（既定 30、1〜30）で、`/camera/image_raw` に出す頻度を変えられます
（`camera.launch.py capture_fps:=10`）。smabo-app は、ブリッジがつながっていて、設定（カメラ）の「外部に送信するデータ」で「映像」がオンのときだけ映像を送ります。

画像の frame は `camera_optical_frame`、`/imu/data` の frame は `imu_link` で、どちらも URDF（`smabo_base.xacro`）にあります。位置は標準的な大きさのスマホをホルダーに付けたときの値です。
スマホの上端が、ロボットから見て右に来る向きで付けたときは、`smabo.urdf.xacro` の `phone_top` を `right` にします。

`/camera/camera_info` は、はじめは校正なし（`k` がすべて 0）です。[camera_calibration](https://docs.ros.org/en/jazzy/p/camera_calibration/) で校正して「COMMIT」を押すと
`~/smabo-robot/camera_info/phone.yaml` に保存し、次からも使います（画像の大きさが校正したときと違うときは、校正なしに戻します）。

オドメトリ（車輪の速さから位置と向きを出す計算）は、画像処理や音声認識と同じく、smabo-app で計算した結果を使うか、
元のデータ（車輪の速さ）を受け取って smabo-ros で計算するかを選べます（`bringup.launch.py` の `odom_source`）。

| `odom_source` | smabo-app の設定（オドメトリ） | `odom_node` がすること |
|---|---|---|
| `app`（既定） | 「オドメトリを計算する」オン、外部に送信するデータ「オドメトリ (/odom)」オン | `server_bridge` が `/server/odom` として入れた smabo-app の `/odom` の時刻を、ROS の時刻に付け直して `/odom` と TF を出す |
| `ros` | 外部に送信するデータ「車輪の速さ (/wheel_vels)」オン（「オドメトリを計算する」はオフでもよい） | `/wheel_vels` を自分で積分して `/odom` と TF を出す。車輪の間隔・共分散・frame 名は移動ロボットの情報（`/mobile_robot_info`）から読む |

どちらでも、`/odom` と `odom → base_link` の TF の時刻は ROS の時刻です（Nav2・SLAM・AMCL は ROS の時刻で TF とデータを突き合わせるため）。
`ros` の計算（`smabo_ros/odometry_core.py`）は smabo-app の `odometry.dart` と同じで、smabo-protocol の
`odometry_cases.json`（`smabo_ros/test/odometry_cases.json`）で両方が同じ結果になることを確かめています。
位置を自分で計算して `/odom` を送る台車では、`app` を使います（`/wheel_vels` がないため、`ros` では計算できません）。
smabo-app で計算しない設定にすると、smabo-web の走行画面にはオドメトリが出ません。
パラメータは `source`（`app` / `ros`）・`publish_tf`・`input_topic`（既定 `server/odom`）・`wheel_topic`（既定 `wheel_vel`）・
`base_topic`（既定 `base`）・`output_topic`（既定 `odom`）。

## LLM のツール（MCP。Nav2・MoveIt2）

smabo-app の LLM（と、その MCP サーバーを使うアプリ）に、`llm_tools` ノードが次のツールを足します。
必要なスタックが動いている間だけ使えます。

| ツール | 引数 | 使える間 | 内容 |
|---|---|---|---|
| `where_am_i` | なし | 保存した地図でナビゲーション中 | 地図の上の位置と、覚えた場所までの距離 |
| `remember_place` | `name` | 同上 | 今いる場所を名前で覚える（`$SMABO_MAPS_DIR/<地図>.places.json`） |
| `go_to_place` | `name` | 同上で、覚えた場所がある | 覚えた場所へ、障害物をよけて行く |
| `go_to_position` | `x_m`・`y_m`・`heading_deg`（任意） | 保存した地図でナビゲーション中 | 地図の上の位置へ、障害物をよけて行く |
| `move_arm_to_pose` | `pose` | MoveIt2 の動作中 | SRDF の `group_state`（例: `arm/ready`）の姿勢にする。速さは関節の上限の 0.3 倍 |

smabo-app 自身のツール（`say`・`move`・`move_arm` など）は、[smabo-app の README](https://github.com/smabo-smartphone-robot/smabo-app#readme) の「LLM と MCP」にあります。

- 動かすツールは、smabo-web の「LLM・MCP に許可すること」で「ロボットを動かす」をオンにしている間だけ呼ばれます
- 「止まって」と言う、ブラウザから操作する、smabo-app との接続が切れる、のどれでも Nav2・MoveIt2 の動きを取り消します
- 自分のノードのツールは、`/tools/list`（`smabo_interfaces/ToolList`。付けた `id` は、結果の `/tools/status` にも付く）に送ると足せます。`server_bridge` が `llm_tools` の分と合わせて smabo-app に送り、つなぎ直したときも送り直します。`/tools/call` を受けて `/tools/result` に返し、`/tools/cancel` が来たら止めてください

## ロボットのモデルとコンテナ

ロボットのモデルは `smabo_description/robots/<名前>.yaml`（`base`・`mobile`・`arm`）です。自分で書いたファイルの
パスを使うこともできます（Docker ではリポジトリがマウントされるので、その中に置きます）。操作画面からアップロードした
ロボットのパッケージ（下記「自分のロボットのパッケージを使う」）もモデルになり、画面の選択肢に加わります。

```yaml
# smabo_description/robots/mobile.yaml
mount: dg01d_e      # none | tt_motor | dg01d_e | neck   (smabo が載っているもの)
breadboard: true
hand: false
arm: null           # アームなし。あり: {model: smabo_arm}
```

ナビゲーション（nav）と動作計画（plan）は、それぞれ自分で使うモデルで動きます（既定: ナビゲーションは `mobile`、動作計画は `arm`。
`SMABO_NAV_ROBOT`・`SMABO_PLAN_ROBOT`。画面からも選べます）。モデルから、その機能が動けるか（台車・アームがあるか）が
決まります（`smabo_ros/robot_config.py`）。コンテナは 3 つとも起動したままで、nav・plan のコンテナの `stack_runner` が、
操作画面で開始・停止された機能を起動・停止します。片方を開始しても、もう片方は止まりません。

| コンテナ | 起動するもの | 機能が動くとき |
|---|---|---|
| core | `bringup.launch.py`: server_bridge・rosbridge・odom・robot_state_publisher・camera・ui_server・robot_manager | いつも |
| nav | `stack_runner` → `nav.launch.py`: Nav2（`navigation_launch.py`）＋ `nav_manager` | 「Nav2 を開始」から「Nav2 を停止」まで。モデルに `mount: dg01d_e`（エンコーダ付きの台車と LiDAR）が要る |
| plan | `stack_runner` → `plan.launch.py`: MoveIt2 `move_group` ＋ `servo_trajectory_bridge` | 「MoveIt を開始」から「MoveIt を停止」まで。モデルに `arm` が要る |

robot_state_publisher の URDF は、動いている機能のモデルを合わせたものです（`robot_config.merge`）。ナビゲーションだけなら
`mobile`、動作計画だけなら `arm`、両方なら `mobile` の台車と LiDAR に `arm` のアームを足したもの（`mobile + arm`）になります。
どちらも動いていないときは `SMABO_ROBOT` のモデルです。MoveIt は自分のモデル（`arm`）の URDF と SRDF で計画するので、
両方動いていても計画できます。台車とアームを両方持つモデル（モバイルマニピュレータ）を作ったときは、両方の機能でそのモデルを
選べば、1 つのモデルで両方が動きます。機能が動いている間にモデルを変えると、その機能は新しいモデルで起動し直します。

**ロボットの速さ・大きさ・関節の範囲**は、smabo-web の「設定」タブ（マイコンの設定）に書いた値を使うので、smabo-ros に書き直す必要はありません。
smabo-app が `/mobile_robot_info`・`/joint_info` で知らせる値を、機能を開始するときに取り込みます（`smabo_ros/robot_limits.py`）。

| 使う所 | 取り込むもの |
|---|---|
| Nav2 | 速さは `nav2_params.yaml` の値とロボットの上限の遅いほう。本体が `robot_radius` より大きければ、本体に合わせて広げる |
| URDF・MoveIt2 | 関節の範囲はロボットの値。速さは `joint_limits.yaml`・URDF の値とロボットの上限の遅いほう |

- ロボットがつながっていないときは、ファイルの値をそのまま使います（最初の開始だけ、値が届くのを 5 秒まで待ちます）。
- 動いている間にロボットの設定を変えたときは、止めずに警告を出します。停止して開始し直すと、新しい値になります。
- アップロードしたパッケージには使いません（下の警告だけ）。URDF の車輪の位置はメッシュに合わせた表示用なので、変わりません。

| トピック | 型 | 内容 |
|---|---|---|
| `/robot/state` | `smabo_interfaces/RobotState`（transient local, 1 秒ごと） | URDF のモデル（`robot`。両方動いているときは合わせたもの）・選べるモデル（`robots`）・それぞれの機能の状態（`nav`・`plan`）・つながっているロボットの上限（`limits`）・`busy`・`message`・`error`。`nav`・`plan` の中は、使うモデル（`robot`）、開始されているか（`enabled`）、そのコンテナの `stack_runner` が動いているか（`available`）、`bt_navigator`・`move_group` が動いているか（`running`）、画面に出す警告（`warnings`）、reload の回数（`rev`） |

#### 指令のサービス

指令はサービスです。終わってから `success` と `message`（失敗した理由）を返すので、複数の画面やプログラムから呼んでも、自分の指令の結果がわかります。

| サービス | 型 | 内容 |
|---|---|---|
| `/robot/start_stack`・`/robot/stop_stack` | `smabo_interfaces/StackCommand`（`stack`: `nav` か `plan`） | その機能だけを開始・停止する |
| `/robot/reload_stack` | 同上 | モデルのファイルを読み直す。動いていれば起動し直す |
| `/robot/set_model` | `smabo_interfaces/SetRobotModel`（`stack`・`robot`） | その機能で使うモデルを選ぶ |
| `/nav/start_mapping`・`/nav/stop` | `std_srvs/Trigger` | SLAM を始める・止める |
| `/nav/save_map` | `smabo_interfaces/SaveMap`（`name`） | SLAM で作った地図を保存する |
| `/nav/start_navigation` | `smabo_interfaces/StartNavigation`（`name`） | 保存した地図でナビゲーションを始める |

- `/robot/start_stack` の `success` は、開始を受け付けて URDF を切り替えたところまでです。使える状態になったかは `/robot/state` の `nav.running`・`plan.running` で見ます
- 例: `ros2 service call /nav/save_map smabo_interfaces/srv/SaveMap "{name: room_1}"`

### 自分のロボットのパッケージを使う

smabo 以外のロボット（自分で作ったアームや台車）で、動作計画やナビゲーションを動かせます。ファイルを手で置く必要は
ありません。その機能を起動するのに必要なファイルをすべて入れた zip を、操作画面からアップロードします。

1. 動作計画タブかナビゲーションタブで、「〜で使うモデル」の横の「ロボットモデルの追加」を押します。
2. 名前を入れ（省略すると zip の名前）、zip を選んで「アップロードして確認」を押します。
3. 必要なファイルがそろっているか、中身が合っているかの結果が出ます。足りないもの・合わないものがあると保存しません。
   そろっていれば保存し、その機能のモデルの選択肢に加わります（「使う」で切り替え）。

zip の中のファイルは、置き場所によらず、名前と中身で探します。同じ種類のファイルが 2 つあるとエラーです。

| 機能 | 必要なファイル | 確かめること |
|---|---|---|
| 動作計画 | ロボット全体の URDF（`.urdf`。なければ他から include されていない `.xacro`。引数なしで展開できるもの）、SRDF（`.srdf`）、`kinematics.yaml`、`joint_limits.yaml`、`moveit_controllers.yaml`、任意で `ompl_planning.yaml`（なければ smabo のもの） | SRDF のグループの joint・link が URDF にあるか、`kinematics.yaml` のグループが SRDF にあるか、コントローラーが `FollowJointTrajectory`（専用のドライバーなら `GripperCommand` も可）で、関節が URDF の動く関節か |
| ナビゲーション | ロボット全体の URDF、Nav2 のパラメーター（`nav2_params.yaml`）、SLAM の設定（Cartographer の `.lua` か slam_toolbox の `.yaml`。両方あれば Cartographer） | URDF に `base_link` があるか（smabo のオドメトリが `odom → base_link` を出すため）。`laser` がない（マイコンの LiDAR は `/scan` を `laser` で送る）、Nav2・SLAM のフレームが URDF にない、などは警告 |

- どちらも、URDF が使うメッシュ（`.stl`・`.dae`・`.obj`）が zip に入っているかを確かめます。`package://<パッケージ>/<パス>` は zip の中から探します。
  MoveIt Setup Assistant が作ったパッケージと、URDF のパッケージを一緒に zip にすれば、そのまま使えます。
- 取り込むのは URDF・xacro・SRDF・YAML・Lua・XML・メッシュと画像だけです（1 回 64 MB まで）。
- 保存先は、smabo-ros を動かしている PC の `~/smabo-robot` です（`<名前>/` にファイル、`<名前>.yaml` にモデル）。なければ自動で作ります。
  Docker では `docker-compose.yml` がこのフォルダをマウントします（地図の `~/smabo-maps` と同じ）。
- アップロードのときに、動かすもの（動作計画は「アームを動かすもの」、ナビゲーションは「台車を動かすもの」）を選びます。
- 「マイコンのサーボ」では、コントローラーごとに `servo_trajectory_bridge` が `FollowJointTrajectory` のアクションを受け、`/joint_trajectory` に出します。
  実機で動かすには、関節の名前をマイコンの設定の `servos.joints` に同じ名前で入れます。名前がない・角度の範囲が URDF と違うときは、
  動作計画タブに警告が出ます（計画は止めません）。
- 「アーム専用の ROS 2 ドライバー」では、`servo_trajectory_bridge` を起動しません（`SMABO_PLAN_SIM=true` のときだけ、代わりに起動します）。ドライバーは、同じ ROS 2 の
  ネットワーク（同じ `ROS_DOMAIN_ID`）で自分で起動します。ドライバーに要るのは次の 2 つです（ros2_control の `joint_trajectory_controller` と
  `joint_state_broadcaster` が出すものと同じです）。
  - `moveit_controllers.yaml` に書いたアクション（例: `/joint_trajectory_controller/follow_joint_trajectory`）を受ける。取り消されたら、その場で止まる
  - 今の関節の位置を `/joint_states` に出す
- URDF は smabo-ros が `/robot_description` に出すので、ドライバー側の robot_state_publisher は起動しません
- MoveIt が動いていてアクションを受けるものがない間は、動作計画タブに警告が出ます
- 「台車専用の ROS 2 ドライバー」でも、ドライバーは自分で起動します。ドライバーに要るのは次の 2 つです。
  - 速さの指令を `/robot/cmd_vel` で受ける（`/cmd_vel` ではありません。例: `ros2 run <パッケージ> <ノード> --ros-args -r cmd_vel:=robot/cmd_vel`）
  - `/odom` と、その TF（`odom → base_link`）を出す。`/scan` とその frame も、自分で出します
- 専用のドライバーの台車・アームは、smabo-web・LLM のツール（`move`・`turn`・`move_servo`・`move_arm`・`set_gripper`）からも、マイコンのロボットと同じように動かせます（モデルをその機能で使うように選び、ドライバーが動いていれば、Nav2・MoveIt は止まっていてもかまいません）。
  `server_bridge` が、ドライバーを smabo-app に「機器」としてつなぎます（smabo-protocol の README「ロボットの機器になる方法」）。マイコンの台車と、専用のドライバーのアームを一緒に使うこともできます。
  - Nav2 の `/cmd_vel` は、`server_bridge` がそのまま `/robot/cmd_vel` に出します（smabo-app にも送ります）。手動の操作とは優先順位がないので、ナビゲーション中は手動で動かさないでください
  - 台車: 速さは `nav2_params.yaml` の上限に収めます。指令が 0.5 秒とぎれるか、smabo-app との通信が切れたら止めます
  - `move_arm`・`set_gripper` に使うアームの形は、URDF と SRDF（`end_effector` と、グリッパーの `open`・`close` の `group_state`）から作って smabo-app に知らせます
  - アーム: 範囲は URDF に収め、速さは URDF の上限と 60°/s（直動は 0.05 m/s）の遅いほうにします。通信が切れたら、動きを取り消します。MoveIt の計画は、smabo-app を通らず、ドライバーに直接届きます
- パッケージの `nav2_params.yaml` の速さの上限が、ロボットの上限（smabo-app の `/mobile_robot_info`）より速いときは、ナビゲーションタブに警告が出ます（値は変えません）
- 同じ名前でアップロードし直すと置き換わります。その機能が動いていれば、新しいファイルで起動し直します。
- パッケージの URDF はロボット全体なので、ほかのモデルと合わせられません。両方の機能が動いているときは、ナビゲーションのモデルの URDF が
  使われ、もう片方に警告が出ます。
- 画面に認証はないので、同じ LAN の誰でもアップロードできます。ほかのサイトのページからの操作は受け付けません（rosbridge も同じです）。

## 地図作成からナビゲーションまで

nav コンテナでは、Nav2 のナビゲーションサーバ（planner / controller / bt_navigator）は「Nav2 を開始」してから止めるまで動き続け、
`map` フレームと `/map` を出す部分だけを `nav_manager` ノードが子プロセスとして切り替えます。

| モード | 起動するもの | `map → odom` / `/map` |
|---|---|---|
| `mapping` | Cartographer（`smabo_navigation` の `cartographer.launch.py`。設定は `config/cartographer_2d.lua`） | SLAM が生成 |
| `navigation` | nav2_bringup `localization_launch.py`（map_server＋AMCL） | 保存済み地図と AMCL |
| `off` | なし | なし（`/odom` のみで手動走行） |

SLAM は Cartographer を使います。slam_toolbox は、ロボットが一定距離（`minimum_travel_distance`）
進むまでスキャンを取り込まないので、その場回転の向きを車輪オドメトリだけで決めてしまいます。
回転中にずれた向きを、次に進んだときのスキャン照合（±20° ほど）で直しきれないと地図が崩れます。
Cartographer はスキャンごと（向きが 1° 変わるごと）に照合するので、その場回転も LiDAR で追従します。
slam_toolbox に戻すときは `nav.launch.py` の `slam_backend:=slam_toolbox` です。

smabo-ros の操作画面の Navigation タブから次の順に操作します。

0. Nav2 が止まっていれば **Nav2 を開始**（Start Nav2）
1. **Start SLAM** → smabo-web の走行タブなどでロボットを走らせて地図を作る（3D ビューに `/map` が育つ）
2. 名前を付けて **Save** → `maps_dir/<名前>.yaml` と `.pgm`（`nav2_map_server map_saver_cli`）
3. 保存済み地図を選んで **Use** → map_server＋AMCL に切り替え。直前まで SLAM で作っていた地図なら、
   SLAM 上のロボット位置を `/initialpose` として AMCL に引き継ぐので、そのままゴールを指定できます
   （それ以外は Initial Pose で位置を合わせてから）

プロトコル（PC の rosbridge 経由。smabo-app のサーバーはこれらのトピックを転送しません）:

| トピック | 型 | 内容 |
|---|---|---|
| `/nav/state` | `smabo_interfaces/NavState`（transient local, 1 秒ごと） | `mode`（`off`・`mapping`・`navigation`）・`map`・`maps`（名前・保存した時刻・解像度）・`maps_dir`・`busy`・`message` |

指令は[サービス](#指令のサービス)です。

地図名は英数字と `_ . -`（64 文字まで）。Docker では `docker-compose.yml` がホストの `~/smabo-maps` を
`/opt/smabo_maps`（`SMABO_MAPS_DIR`）にマウントするので、コンテナを作り直しても地図は残ります。

## smabo-ros の操作画面（3D ビューア）

smabo-ros の操作画面（`web/`、React＋roslibjs＋three.js）には **Navigation**・**Motion Plan** タブがあります。
Docker のイメージを作るときにビルドされ（`docker/Dockerfile` の最初の段）、`ui_server` が `/opt/smabo_ui` から配ります。

| ナビゲーション | 動作計画 |
|---|---|
| ![ナビゲーションの画面](docs/images/screen_nav_ja.webp) | ![動作計画の画面](docs/images/screen_plan_ja.webp) |

- **Navigation**: Nav2 の RViz 表示に相当。真上からの 2D 表示（3D に切り替え可）に、地図・global / local
  コストマップ・`/plan`・`/local_plan`・footprint・AMCL のパーティクル・`/scan`・ロボット URDF を重ねて描画し、
  「2D Pose Estimate」（`/initialpose`）・「Nav2 Goal」（`navigate_to_pose` アクション）は地図上をクリック＆ドラッグで
  指定します（数値入力も可）。SLAM → 地図保存 → 保存地図でナビの切り替え。
- **Motion Plan**: MoveIt の MotionPlanning パネル相当。URDF・SRDF・メッシュを
  `robot_model_server`（`/smabo/get_file`）から rosbridge 経由で取得して three.js で描画し、
  現在の姿勢（`/joint_states`）・目標姿勢（半透明）・計画した軌道（アニメーション）を表示。
  目標は関節スライダー・SRDF の登録姿勢・アーム先端のドラッグ（`/compute_ik` による位置のみの IK）で
  指定し、`/plan_kinematic_path` で計画、`/execute_trajectory` で実行します。停止ボタンは RViz と同じで、`/trajectory_execution_event` に `stop` を送り、その場で止めます。rosbridge が
  アクションに対応していない場合は、計画した軌道を `/joint_trajectory` へ直接送れます。

画面は、自分を配った PC の rosbridge（`<PC>:9090`）に開いたときに接続します。画面を手元で直すときは
`cd web && npm ci && npm run dev` で開発サーバーを動かし、`?rosbridge=<PC>:9090` で接続先を指定します。

> **TF**: Navigation の表示は `/tf`・`/tf_static` を rosbridge で直接購読して配置するため、
> `tf2_web_republisher` は不要です。

## 動作確認

```bash
# 1) ノード・トピックが上がっているか
ros2 node list      # rosbridge_websocket, odom, robot_manager（＋ nav_runner, nav2 各種 / plan_runner, move_group, servo_trajectory_bridge）
ros2 topic list     # /odom, /scan, /cmd_vel, /joint_states, /map ...

# 2) sim で odom/costmap（別端末でダミー入力）
SMABO_ROBOT=arm ros2 launch smabo_bringup plan.launch.py sim:=true   # 別の端末で bringup.launch.py も
ros2 topic pub -r 20 /server/odom nav_msgs/msg/Odometry \
  '{header: {frame_id: odom}, child_frame_id: base_link, pose: {pose: {position: {x: 0.5}, orientation: {w: 1.0}}}}'   # → /odom と TF が出る
ros2 topic echo /odom

# 3) MoveIt 実行が /joint_trajectory を出すか
ros2 action list    # /smabo_arm_controller/follow_joint_trajectory, /smabo_gripper_controller/follow_joint_trajectory, /move_action, /execute_trajectory
ros2 service list | grep -E 'get_file|compute_ik|plan_kinematic_path'
ros2 topic echo /joint_trajectory            # Motion Plan の Execute で出力

# 4) 画面
open http://localhost:9091/                     # smabo-ros の操作画面（Navigation / Motion Plan）
```

## 書き方と型の検査

CI と同じ検査を、手元でもかけられます。

```bash
pip install ruff mypy types-PyYAML websockets
ruff check .                                                   # 書き方（決まりは ruff.toml）
mypy smabo_ros/smabo_ros smabo_ros_bridge/smabo_ros_bridge     # 型（設定は mypy.ini）
(cd web && npm run lint)                                       # 操作画面の ESLint
```

## 設計メモ

- オドメトリは、既定では smabo-app（`packages/smabo_server/lib/src/odometry.dart`）が計算し、smabo-ros は時刻を付け直すだけです。`odom_source:=ros` のときだけ `smabo_ros/odometry_core.py` で計算します（同じ計算。smabo-protocol の `odometry_cases.json` で確かめる）。
- トピックの表は **`smabo_ros_bridge.protocol_gen`**（smabo-protocol が生成）に集約。`server_bridge` はそのままの名前で ROS 2 に出し入れする。
- `servo_trajectory_bridge` は MoveIt の `FollowJointTrajectory`（arm・gripper の 2 アクション）を
  `/joint_trajectory`（`trajectory_msgs/JointTrajectory`）へ転送するだけ。時間追従はマイコン側が行う。
  `simulate:=true` のときのみ `/joint_states` を疑似配信。
- ロボットモデル（`smabo_description`）は smabo-mcu の関節名・角度範囲・車輪ジオメトリに整合
  （`arm_joint_1..4`・`head_pan`・`left/right_hand`、`wheel_separation=0.13`）。
- マイコン側（smabo-mcu）は smabo-app のサーバーにつなぎます（`server_url` を空にした構成では、マイコンの
  `server.host` を PC にすると rosbridge につながります）。接続時に送信トピックを advertise・受信トピックを subscribe します。`/scan` は LD06 を UART 直結し
  `modes.lidar` で配信（`lidar_ld06.py`）。詳細は smabo-mcu の README を参照。
- コンテナ内の DDS（Fast DDS）は **UDP のみ**で、共有メモリ（SHM）トランスポートは使いません
  （`docker/fastdds_udp.xml` を `FASTRTPS_DEFAULT_PROFILES_FILE` で全ノードに適用）。SHM のままだと、
  Nav2・MoveIt の開始・停止を繰り返したあとに、ノードが `publish()` の中で止まったままになることがありました
  （Fast DDS 2.6 の送信スレッドが他プロセスの SHM ポートを待ち続け、rclpy は GIL を持ったまま待つため
  ノード全体が停止）。コンテナどうしは同じホストネットワークの UDP で通信します。

## バージョンと互換性

ほかの smabo リポジトリとは、プロトコル番号が同じものどうしで組み合わせます。版の番号がそろっている必要はありません。決まりは
[smabo-protocol の README](https://github.com/smabo-smartphone-robot/smabo-protocol#バージョンと互換性) にあります。
