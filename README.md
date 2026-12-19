<a name="readme-top"></a>

[JA](README.md) | [EN](README_en.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# SOBIT LIGHT

<!-- 目次 -->
<details>
  <summary>目次</summary>
  <ol>
    <li><a href="#概要">概要</a></li>
    <li>
      <a href="#セットアップ">セットアップ</a>
      <ul>
        <li><a href="#環境条件">環境条件</a></li>
        <li><a href="#インストール方法">インストール方法</a></li>
      </ul>
    </li>
    <li>
      <a href="#実行操作方法">実行・操作方法</a>
      <ul>
        <li><a href="#テレオペレーション遠隔操作">テレオペレーション(遠隔操作)</a></li>
        <li><a href="#rviz2上の可視化">Rviz2上の可視化</a></li>
        <li><a href="#共通の入口sim_minimal">共通の入口：sim_minimal</a></li>
        <li><a href="#シミュレータの実行方法">シミュレータの実行方法</a></li>
        <li><a href="#isaac-simでの実行方法">Isaac Simでの実行方法</a></li>
        <li><a href="#mujocoでの実行方法">MuJoCoでの実行方法</a></li>
      </ul>
    </li>
    <li>
      <a href="#ソフトウェア">ソフトウェア</a>
      <ul>
        <li><a href="#ジョイントコントローラ">ジョイントコントローラ</a></li>
        <li><a href="#ホイールコントローラ">ホイールコントローラ</a></li>
      </ul>
    </li>
    <li>
      <a href="#ハードウェア">ハードウェア</a>
      <ul>
        <li><a href="#パーツのダウンロード方法">パーツのダウンロード方法</a></li>
        <li><a href="#電子回路図">電子回路図</a></li>
        <li><a href="#ロボットの特徴">ロボットの特徴</a></li>
        <li><a href="#部品リストbom">部品リスト（BOM）</a></li>
      </ul>
    </li>
    <li><a href="#マイルストーン">マイルストーン</a></li>
    <li><a href="#参考文献">参考文献</a></li>
  </ol>
</details>

## 概要

![SOBIT LIGHT](sobit_light/docs/img/sobit_light.png)

Preferred Robotics(c)が開発した[カチャカ](https://kachaka.life/home/)という移動機構を用いたSOBITS自作のモバイルマニピュレータを動かすためのライブラリです．

> [!CAUTION]
> 初心者の場合，実機のロボットを扱う際に，先輩方に付き添ってもらいながらロボットを動かしましょう．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## セットアップ

本レポジトリのセットアップ方法について説明します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 環境条件

以下の環境を整えてから，インストール段階に進んでください．（jazzy-devel ブランチ想定）

| System  | Version |
| --- | --- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS    | Jazzy Jalisco |
| Python | 3.12 |
| Docker | latest |

> [!NOTE]
> `Ubuntu`や`ROS`のインストール方法に関しては，[SOBITS Manual](https://github.com/TeamSOBITS/sobits_manual#%E9%96%8B%E7%99%BA%E7%92%B0%E5%A2%83%E3%81%AB%E3%81%A4%E3%81%84%E3%81%A6)を参照してください．

> [!IMPORTANT]
> Ubuntu 24.04 では Python の PEP 668 により、環境によっては `pip install` が `externally-managed-environment` で失敗します。
> ROSの依存関係は `install.sh` が rosdep（apt）でインストールします．apt にない `transforms3d` だけは `install.sh` が `pip install --break-system-packages` で入れます。

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### インストール方法

**SOBIT LIGHTを使用するローカル環境，またはコンテナ内でのセットアップ内容**

1. ROS のワークスペース `src` フォルダに移動します．
    ```sh
    cd ~/colcon_ws/src/
    ```

2. 本レポジトリを clone します．（jazzy-devel ブランチ）
    ```sh
    git clone -b jazzy-devel https://github.com/TeamSOBITS/sobit_light
    ```

3. レポジトリの中へ移動します．
    ```sh
    cd sobit_light/
    ```

4. 依存パッケージをインストールします（SOBITS のリポジトリをクローンし，`package.xml` に記載された ROS 依存パッケージを `rosdep` でインストールします）．
    ```sh
    bash install.sh
    ```

5. ビルドします．
    ```sh
    cd ~/colcon_ws/
    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source ~/colcon_ws/install/setup.bash
    ```

> [!NOTE]
> Docker コンテナ内では udev/systemd が無い構成の場合があります。その場合 `udevadm` に関するメッセージが出ることがありますが、
> 実機USBデバイスをコンテナ内で扱わない用途（例: ビルドのみ、シミュレーション）では問題にならないことがあります。

**ローカル環境でのセットアップ内容（Kachaka ROS Bridge）**
1. Kachaka API のリポジトリを clone します．
    ```sh
    cd ~/
    git clone https://github.com/TeamSOBITS/kachaka-api
    ```

2. 最新の Docker イメージをビルドします．
    ```sh
    cd kachaka-api/
    docker buildx build -t kachaka-api --target kachaka-grpc-ros2-bridge -f Dockerfile.ros2 . --build-arg BASE_ARCH=x86_64 --load
    ```

3. `ROS_DOMAIN_ID` と `RMW_IMPLEMENTATION` を設定します（例: ID を `10`）．
    ```sh
    echo 'export ROS_DOMAIN_ID=10' >> ~/.bashrc
    echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
    source ~/.bashrc
    ```

> [!IMPORTANT]
> データ通信のため，ローカル環境以外(Docker等)でROSのワークスペースを使用している場合は，`ROS_DOMAIN_ID`の値を統一させる必要があります．

4. Kachaka の IP アドレスを確認します．
    1. Kachakaに「ねぇカチャカ、IPアドレスを教えて」と話しかける（読み上げ）
    2. Kachakaアプリの「設定」→「設定・情報」→「アプリ情報」→「カチャカ」→「IPアドレス」

5. Kachaka との ROS Bridge を簡単に立ち上げられるように `alias` を設定します．
    ```sh
    echo 'alias kachaka="bash ~/kachaka-api/tools/ros2_bridge/start_bridge.sh"' >> ~/.bashrc
    source ~/.bashrc
    ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## 実行・操作方法

1. [ローカル環境] KachakaとのROS BridgeのDockerコンテナを立ち上げます．
    ```sh
    kachaka <カチャカのIPアドレス> sobit_light no yes
    ```
> [!NOTE]
> `sobit_light`を書くことによって，ロボットの`namespace`を設定しています．また，`no`では，Kachaka側のrobot_descriptionの発行を停止させます．詳細は[Dockerを用いたros2_bridgeの起動](https://github.com/TeamSOBITS/kachaka-api/blob/jazzy-devel/docs/ROS2.md#%E3%83%96%E3%83%AA%E3%83%83%E3%82%B8%E3%81%AE%E8%B5%B7%E5%8B%95)を確認してください．\
> Kachaka APIに頼らず自分のPCでナビゲーションを行う場合（SOBITS Navigation StackでSOBIT LIGHTを動かす場合）は，最後の`yes`を`no`に変更してください．Kachaka側の地図が無効になり，PC側の地図と競合しないTF構造になります．詳しくは[カチャカでemcl2を動かす方法](https://zenn.dev/ame_b/articles/da4636a0a8048f)を参照してください．

> [!WARNING]
> Kachaka の IP は変わる可能性がありますのでご注意ください．

2. SOBIT LIGHT をインストールしている環境内で `real_minimal.launch.py` を実行します．
   ```sh
   ros2 launch sobit_light_bringup real_minimal.launch.py
   ```
   ヘッドカメラはユニットによってRealSense D435とD415があります．D415のユニットでは`head_cam_type:=d415`を付けてください（デフォルト`d435`．URDFのカメラ本体とレンズのフレーム位置が変わり，フレーム名とトピックは同じです）．`sim_minimal.launch.py`，`robot.launch.py`，`display.launch.py`，`move_group.launch.py`も同じ引数を持ちます（Isaac SimとMuJoCoのロボットUSD/MJCFは記述子`sobit_light.robot.yaml`の`urdf.args.head_cam_type`で書き出されます）．実機ドライバは[head_cam_param.yaml](sobit_light_bringup/config/head_cam_param.yaml)の`serial_no`のカメラを開くため，ユニットのカメラのシリアル番号に合わせてください．

ロボットが立ち上がらない・Kachakaとの通信ができていない場合は，次を確認してください．
- 緊急停止ボタンが押下されていないか
- バッテリが十分に充電されているか
- USB hub がパソコンと接続されているか
- Dynamixelのポート（`install.sh`が`~/.bashrc`に書き込む`DXL_SL_PORT`．`/dev/serial/by-id/`のU2D2から求めた`/dev/ttyUSB*`）が正しいか
- Kachaka IP が正しいか
- `ROS_DOMAIN_ID` が一致しているか

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### テレオペレーション(遠隔操作)

1. コントローラーを使用するための ROS パッケージの確認
```sh
dpkg -l | grep ros-jazzy-joy-linux
```

2. Bluetooth を使用して PC と dualshock の接続を行う
    1. DualShockのHOMEボタンとSHAREボタンを青色に点滅するまで同時に長押しします．
    2. Bluetoothをオンにし，"Wireless Controller"を選択します．
    3. 点滅が止まり，青色の点灯に変われば接続完了です．

3. `real_minimal.launch.py` を `enable_teleop:=true` で起動後（`ros2 launch sobit_light_bringup real_minimal.launch.py enable_teleop:=true`）、テレオペ launch を起動
```sh
ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=sobit_light device:=ps4
```

> [!NOTE]
> [sobits_teleop](https://github.com/TeamSOBITS/sobits_teleop)は`install.sh`ではcloneされません．使用する場合はワークスペースの`src`に（`jazzy-devel`ブランチで）cloneしてビルドしてください．

<details>
<summary>DualShockのボタンと操作方法</summary>

各操作のジョイントの動きは次の通りです（[sobits_teleopのconfig/sobit_light/ps4.yaml](https://github.com/TeamSOBITS/sobits_teleop/blob/jazzy-devel/config/sobit_light/ps4.yaml)）．

#### マニピュレータ部

| 操作 | X軸のジョイント | Y軸のジョイント |
| :---: | --- | --- |
| △ + Lスティック | head_yaw_joint | head_pitch_joint |
| ○ + Lスティック | arm_shoulder_roll_joint | arm_shoulder_pitch_joint |
| ✕ + Lスティック | arm_forearm_roll_joint | arm_elbow_pitch_joint |
| □ + Lスティック | arm_wrist_roll_joint | arm_wrist_pitch_joint |
| Rスティック（X軸） | hand_joint（右で閉じる） | |
>また，[L2]を押しながら操作するとジョイントの速度が上がります．

| 操作 | 動作 |
| :---: | --- |
| SHARE + △ | `initial_pose` |
| SHARE + ○ | `shutdown_pose` |
| SHARE + ✕ | `detecting_pose` |
| SHARE + □ | `initial_moving_pose` |

#### 台車（Kachaka）部

| 操作 | X軸 | Y軸 |
| :---: | --- | --- |
| R1 + Lスティック | 旋回 | 前進・後退 |

>R1と同時に[R2]を押すと台車の速度が上がります．
</details>

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### Rviz2上の可視化

```sh
ros2 launch sobit_light_description display.launch.py
```

![SOBIT LIGHT Display with Rviz](sobit_light/docs/img/sobit_light_rviz.png)

Rerunでの可視化ブリッジは https://github.com/TeamSOBITS/sobits_viz にあります．
`ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_light use_sim_time:=true` で起動できます（`sim_minimal`・`real_minimal`では`enable_viz:=rerun`でも起動できます）．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 共通の入口：sim_minimal

[sim_minimal.launch.py](sobit_light_bringup/launch/sim_minimal.launch.py)を使うと，以下の3つのシミュレータを1つのコマンドで起動できます．
`simulator:=gz|isaac|mujoco`（デフォルトは`gz`）で`sobits_sim_worlds.sim_launch`のシミュレータごとの起動処理を選択します．その他の引数は各シミュレータの引数の和集合であり，空のままの引数には選択したシミュレータのデフォルトが入ります（`--show-args`で一覧を確認できます）．
全SOBITSロボット共通の引数（ワールド，出現位置，`enable_viz`など）は`sobits_sim_worlds.sim_launch`で定義され，SOBIT HOMEやSOBIT PROと同じ名前・デフォルトです．`world_model`のデフォルトはどのシミュレータでも`rcjo2026_arena`です．

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=mujoco world_model:=rcjo2025_arena
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### シミュレータの実行方法

SOBIT LIGHTはGazebo Harmonicのシミュレーション環境を持ち，実機がなくても動作を確認できます．

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py
```

現時点では，これらの仮想環境が用意されています．

| World Name | 説明 |
| --- | --- |
| `empty` | 家具などのない環境を出現（SOBIT LIGHT用の物理設定）． |
| `wrs` | WRS2020に実施されたTidy Up環境を出現． |
| `small_house` | AWSが開発された小型住宅のレイアウトを出現．|
| `precomp2025_arena` | 2025年プレ大会のアリーナを出現． |
| `rcjo2025_arena` | RCJ Open 2025のアリーナを出現． |
| `rcjo2026_arena` | RCJ Open 2026のアリーナを出現（デフォルト）． |
| `rcw2026_arena` | RoboCup 2026のアリーナ（ヒンジ付きドア）を出現． |

その他のレイアウト（`rcw2026_hri`など）は[sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds)の`config/worlds/`にあります．

環境は起動引数`world_model`（またはワールドファイルの絶対パス）で選択します．`world_closed:=true`で閉じたアリーナ（高さ2.5 mの壁，天井，部屋ごとの照明）になります．ワールドは[sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds)経由で読み込まれ，Gazeboのモデルパスもそこで設定されます．

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py world_model:=rcw2026_arena world_closed:=true
```


正常に動作した場合は，次のようなGazeboの画面が表示されます．
![SOBIT LIGHT Gazebo Harmonic](sobit_light/docs/img/sobit_light_gz_sim.png)

> [!TIP]
> 実機と同じようなセンサも搭載されていますので，パソコンによって処理が重くなる可能性がありますので，不要なセンサは起動引数で無効にしてください（デフォルトはすべて`true`）：`enable_front_cam_color`，`enable_back_cam_color`，`enable_head_cam_color`，`enable_head_cam_depth`，`enable_hand_cam_color`，`enable_hand_cam_depth`，`enable_lidar`，`enable_imu`（Gazeboのみ）．

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py enable_front_cam_color:=false enable_back_cam_color:=false
```

また，複数のSOBIT LIGHTを同じシミュレーション環境でも出現できます．
そのために，2台目以降のロボットを[robot.launch.py](sobit_light_bringup/launch/robot.launch.py)の`simulator:=gz`で起動中のワールドに1台ずつ出現させてください．

`robot_name`はロボット間で異なる値を持つ必要があります．
さらに，`robot_coords_x`，`robot_coords_y`，および`robot_coords_z`でロボットの出現座標を変更できます．

一例はこちらとなります．
```python
...
# Launch Robot No. 1
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        PathJoinSubstitution([
            FindPackageShare('sobit_light_bringup'),
            'launch',
            'robot.launch.py'
        ])
    ]),
    launch_arguments={
        'robot_name': 'sobit_light_1',
        'simulator': 'gz',
        'robot_coords_x': '0', # x 
        'robot_coords_y': '0', # y
        'robot_coords_Y': '0', # yaw
        ...
    }.items()
),
# Launch Robot No. 2
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        PathJoinSubstitution([
            FindPackageShare('sobit_light_bringup'),
            'launch',
            'robot.launch.py'
        ])
    ]),
    launch_arguments={
        'robot_name': 'sobit_light_2',
        'simulator': 'gz',
        'robot_coords_x': '0', # x 
        'robot_coords_y': '2', # y
        'robot_coords_Y': '0', # yaw
        ...
    }.items()
),
...
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### Isaac Simでの実行方法

Gazeboの代わりにIsaac Sim 6.1も利用できます．Isaac Simはホスト側で手動で起動し，コンテナからサービス経由で操作します．
ホスト側の準備（Isaacのインストール，アセット，`~/colcon_ws`のリンク）は[sobits_sim_worldsのREADME](https://github.com/TeamSOBITS/sobits_sim_worlds/blob/jazzy-devel/README.ja.md#isaac-sim)を参照してください．

1. ホスト側でランナーを起動し，そのままにしておきます．
    ```sh
    ~/colcon_ws/src/urdf2usd_ros/scripts/isaac_sim.sh
    ```
2. コンテナ内でロボットを起動します．ワールドの読み込み，ロボットの出現，ROSスタックの起動まで自動で行われます．
    ```sh
    ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=isaac world_model:=rcjo2025_arena
    ```

launchをCtrl-Cで終了しても，Isaacは起動（再生）したままです．再度launchするとワールドを読み込み直してロボットを出現させます．GUIで開いたワールドをそのまま使う場合は`spawn_only:=true`を指定してください．

[sim_minimal.launch.py](sobit_light_bringup/launch/sim_minimal.launch.py) `simulator:=isaac`はGazebo起動のモジュール・センサの引数（`enable_imu`を除く）に加えて，以下の引数を持ちます．
センサの引数を`false`にすると，Isaac内でもそのセンサが無効になります（出現前にそのグラフを無効化します）．モジュールの引数はROS側のコントローラを起動しないだけです．

| 引数 | デフォルト | 説明 |
| --- | --- | --- |
| `world_model` | `rcjo2026_arena` | 読み込むワールド（`<asset_root>/usd/<name>.usda`），またはUSDファイルの絶対パス． |
| `world_closed` | `false` | `_closed`版（壁，天井，部屋の照明付き）を読み込む． |
| `asset_root` | （空） | アセットのディレクトリ．空の場合は`SOBITS_SIM_ASSET_ROOT`，それもなければsobits_sim_worldsの`export/`を使用． |
| `robot_usd` | （空） | ロボットのUSD．空の場合は`<asset_root>/usd/robots/sobit_light/sobit_light.usd`を使用． |
| `spawn_only` | `false` | ワールドを読み込まず，Isaac GUIで開いているワールドを使用． |
| `wait_timeout` | `120` | ランナーのサービスを待つ秒数． |

`robot.launch.py`は`simulator`引数（`none`，`gz`，`isaac`，`mujoco`．デフォルトは実機の`none`で，SOBIT HOMEやSOBIT PROと同じ）を持ちます．旧`enable_gz`引数は廃止され，渡すと起動を中止します．
`isaac`の場合，spawnerはロボットUSD内の`controller_manager`を最大120秒待ちます．カメラ（カラーの`compressed`はH.264），デプスの点群，LiDAR，`/clock`はIsaacが配信するため，ROS側ではデプスの変換（16UC1，`compressedDepth`付き），cmd_vel・オドメトリの中継，アクションサーバ，MoveItだけが起動します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### MuJoCoでの実行方法

MuJoCoはSOBITS版の[mujoco_ros2_control](https://github.com/TeamSOBITS/mujoco_ros2_control)（ブランチ`main`，sobits_sim_worldsの`install.sh`がcloneしてソースからビルド．`ros-jazzy-mujoco-ros2-control`のリリースには`mujoco_sim_server`がありません）によりコンテナ内で動作するため，ホスト側の準備は不要です．
ワールドが先，ロボットは後：`mujoco_sim_server`（sobits_sim_worldsの`sim_world.launch.py`）がワールドを読み込み，物理を進め，`/clock`を配信し，`/mujoco_sim_server`で`simulation_interfaces`を提供します．`robot.launch.py simulator:=mujoco`がロボットのMJCFをそこへ出現させて自身の`controller_manager`を動かし，終了時にロボットを削除します．Simulateウィンドウはありません．ロボットのカメラかビューア（`enable_viz`）で確認します．

```sh
# ワールドとロボットを一緒に起動
ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena

# ワールドを先に，ロボットを後から（同じワールドで停止・再起動できる）
ros2 launch sobits_sim_worlds sim_world.launch.py simulator:=mujoco world:=rcw2026_arena
ros2 launch sobit_light_bringup robot.launch.py simulator:=mujoco mujoco_robot:=<asset_root>/mjcf/robots/sobit_light/sobit_light.xml
```

`sim_minimal`は`sim_world.launch.py`をワールド（`<asset_root>/mjcf/<world>[_closed]/`）で，`robot.launch.py`をロボットのMJCF（`<asset_root>/mjcf/robots/sobit_light/sobit_light.xml`）と出現位置で起動します．

[sim_minimal.launch.py](sobit_light_bringup/launch/sim_minimal.launch.py) `simulator:=mujoco`はGazebo起動の引数（出現位置，`enable_imu`を除くモジュール・センサの引数，`enable_viz`）に加えて，`world_model`（デフォルトは`rcjo2026_arena`，またはMJCFの絶対パス），`world_closed`，`asset_root`（Isaacと同じ），`robot_mjcf`（空の場合は`<asset_root>/mjcf/robots/sobit_light/sobit_light.xml`），`mujoco_plugins_config`（空の場合は[mujoco_plugins.yaml](sobit_light_bringup/config/mujoco_plugins.yaml)）を持ちます．

URDFの`ros2_control`ブロックは`SimEntitySystem`（サーバ内の出現したロボットと関節状態・位置／速度指令をやり取りする）に切り替わり（`simulator:=mujoco`），各ジョイントは同名のMJCFアクチュエータを駆動します．台車はGazeboと同様に`wheel_controller`で動かします．
出現前に，[mujoco_plugins.yaml](sobit_light_bringup/config/mujoco_plugins.yaml)のカメラとLiDARのトピックとフレームをサーバに設定します．無効にしたストリームはトピックを持たず，カラーとデプスの両方を無効にしたカメラは描画されません（`policy: disabled`）．`enable_lidar:=false`ではLiDARをROSに配信しません．カメラはすべてワールドの`camera_rate`（`sim_world.launch.py`）で描画されます．

**既知の違い**：

- IMUはありません（`imu`トピックは配信されません）．
- `mujoco/ground_truth`（`nav_msgs/Odometry`，フレーム`world`，子フレームは自由ボディ`base_link`）：物理エンジンから直接得た真の位置と速度（子フレーム表現）です（ホイールオドメトリとは別）．
- `<cam>/depth/image_raw`は実機のドライバと同じ`16UC1`（ミリメートル）で，フレームは`<cam>_color_optical_frame`です（1つのMuJoCoカメラがカラーとデプスを描画するため）．MuJoCoは`32FC1`（メートル）を`depth/image_float`に描画し，`sobits_sim_worlds`の`sim_depth_to_mm`が実機のカメラと同様に距離範囲（記述子の`range_m`）外を0として変換して配信します（GazeboとIsaacも同様）．そのため`compressedDepth`は可逆です．`<cam>/depth/camera_info`はカラーのものを中継し，`depth/points`はGazeboと同様に`depth_image_proc`で生成します．
- `<cam>/aligned_depth_to_color/image_raw`（＋`camera_info`，`compressedDepth`）はカラー画像の画素グリッドに合わせた深度で，`<cam>/color/image_raw`と同じタイムスタンプです．実機のRealSenseドライバ（`align_depth.enable`）やSOBIT HOME・SOBIT PROと同じです．Gazeboでは`depth_image_proc`のregisterノードが深度センサ（D435・D415ともカラーから15 mm）を再投影し，Isaac SimとMuJoCoでは深度がカラーカメラから描画されるため2つ目の`sim_depth_to_mm`がこの名前で配信します．カラー画素で深度を引くときはこちらを使ってください．
- LiDARはGazeboのLiDARの形状から出力した`mujoco.plugin.lidar`センサです（640本，±2.487 rad，0.1〜10 m，10 Hz）．検出なしは`-1`となります．
- ハンドカメラは実機のD405と同じ848×480で描画します．GazeboとIsaacは5 Hz，MuJoCoは全カメラをワールドの`camera_rate`で描画します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## ソフトウェア

<details>
<summary>SOBIT LIGHTと関わるソフトの情報まとめ</summary>


### ジョイントコントローラ

SOBIT LIGHTのパンチルト機構とマニピュレータを動かすための情報まとめです．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### 動作方法

1. `move_to_pose` : 決められたポーズに動かします．
    ```yaml
    # MoveToPose.action
    # Goal
    string pose_name                                # Target pose name
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    string[] current_joint_names                    # Currently moving joint name(s)
    float32[] current_joint_rad                     # Currently moving joint position(s)
    # float32[] current_joint_vel                   # Currently moving joint velocity(s)
    builtin_interfaces/Duration move_time           # Elapsed time length
    ```

> [!NOTE]
> 既存のポーズは[pose_list.yaml](sobit_light_library/config/pose_list.yaml)に確認できます．ポーズの作成方法については[ポーズの設定方法](#ポーズの設定方法)をご参照ください．

2. `move_joint` : 指定されたジョイント(複数でも可)を任意の角度に動かします．
    ```yaml
    # MoveJoint.action
    # Goal
    string[] target_joint_names                     # Target joint name(s)
    float64[] target_joint_rad                      # Target joint position(s)
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    string[] current_joint_names                    # Currently moving joint name(s)
    float32[] current_joint_rad                     # Currently moving joint position(s)
    # float32[] current_joint_vel                   # Currently moving joint velocity(s)
    builtin_interfaces/Duration move_time           # Elapsed time length
    ```

> [!NOTE]
> ジョイント名については[ジョイント名](#ジョイント名)をご確認ください．

3. `get_hand_to_coord`（サービス） : ハンドをxyz座標に届くように各関節の角度を確認します．
    ```yaml
    # GetHandToTargetCoord.srv
    # Request
    geometry_msgs/TransformStamped target_coord     # Target coordinates

    ---
    # Result
    geometry_msgs/Pose move_pose                    # Moving pose for grasping
    string[] target_joint_names                     # List of joint names to move
    float64[] target_joint_rad                      # List of joint angles to move
    bool success                                    # Enable grasp
    string message                                  # Result message
    ```

4.  `get_hand_to_tf`（サービス） : ハンドをtf名に届くように各関節の角度を確認します．
    ```yaml
    # GetHandToTargetTF.srv
    # Request
    string target_frame                             # Frame name to be grasped
    geometry_msgs/TransformStamped tf_differential  # Differential coordinates of Target frame
    ---
    # Result
    geometry_msgs/Pose move_pose                    # Moving pose for grasping
    string[] target_joint_names                     # List of joint names to move
    float64[] target_joint_rad                      # List of joint angles to move
    bool success                                    # Enable grasp
    string message                                  # Result message
    ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### ジョイント名

SOBIT LIGHTのジョイント名とその定数名を以下の通りです．

| ジョイント番号 | ジョイント名 | ジョイント定数名 |
| :---: | --- | --- |
| 0 | arm_shoulder_roll_joint  | kArmShoulderRollJoint  |
| 1 | arm_shoulder_pitch_joint | kArmShoulderPitchJoint |
| 2 | arm_elbow_pitch_joint    | kArmElbowPitchJoint    |
| 3 | arm_forearm_roll_joint   | kArmForearmRollJoint   |
| 4 | arm_wrist_pitch_joint    | kArmWristPitchJoint    |
| 5 | arm_wrist_roll_joint     | kArmWristRollJoint     |
| 6 | hand_joint               | kHandJoint             |
| 7 | head_yaw_joint           | kHeadYawJoint          |
| 8 | head_pitch_joint         | kHeadPitchJoint        |

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### ポーズの設定方法

[pose_list.yaml](sobit_light_library/config/pose_list.yaml)というファイルでポーズの追加・編集ができます．以下のようなフォーマットになります．

```yaml
/**:
  ros__parameters:
    poses:
      - shutdown_pose
      - initial_pose
      - initial_moving_pose
      - detecting_pose
      ...

    initial_pose:
      arm_shoulder_roll  : 0.0
      arm_shoulder_pitch : -1.5708
      arm_elbow_pitch    : 0.0
      arm_forearm_roll   : 0.0
      arm_wrist_pitch    : 0.0
      arm_wrist_roll     : 0.0
      head_yaw           : 0.0
      head_pitch         : 0.0
...
```  

定義したいポーズ名を`poses`に追加し，その後ポーズ名の下に各ジョイントの角度を設定します．

> [!NOTE]
> ジョイント名に`_joint`を付ける必要はありません．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### ホイールコントローラ

SOBIT LIGHTの移動機構(Kachaka)を動かすための情報まとめです．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### 動作方法

1.  `move_wheel_linear` : 並進（前進・後退のみ）に移動させます．(単位：m)
    ```yaml
    # MoveWheelLinear.action
    # Goal
    geometry_msgs/Point target_point                # Target Translational Distance
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    geometry_msgs/Point current_point               # Currently displaced distance
    builtin_interfaces/Duration move_time           # Currently elapsed time
    ```  

2.  `move_wheel_rotate` : 回転運動を行う．(単位：rad)
    ```yaml
    # MoveWheelRotate.action
    # Goal
    float32 target_yaw                              # Target Rotational Distance
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    float32 current_yaw                             # Currently rotated angle
    builtin_interfaces/Duration move_time           # Currently elapsed time
    ```

> [!TIP]
> モバイルベースの移動にはKachaka-APIライブラリも利用できます。詳しくは日本語のみの[ドキュメント](https://github.com/pf-robotics/kachaka-api/blob/main/docs/kachaka_api_client.ipynb)をご参照ください。

</details>

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## ハードウェア
SOBIT LIGHTはオープンソースハードウェアとして[OnShape](https://cad.onshape.com/documents/1c0eb7c7c35643f91262c58d/w/47103fedd1427abad418bed6/e/7c302d4657958e64c759a35a)にて公開しております．

![SOBIT LIGHT in OnShape](sobit_light/docs/img/sobit_light_onshape.png)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<details>
<summary>ハードウェアの詳細についてはこちらを確認してください．</summary>

### パーツのダウンロード方法

1. Onshapeにアクセスしましょう．

> [!NOTE]
> ファイルをダウンロードするために，`OnShape`のアカウントを作成する必要はありません．ただし，本ドキュメント全体をコピーする場合，アカウントの作成を推薦します．

2. `Instances`の中にパーツを右クリックで選択します．
3. 一覧が表示され，`Export`ボタンを押してください．
4. 表示されたウィンドウの中に，`Format`という項目があります．`STEP`を選択してください．
5. 最後に，青色の`Export`ボタンを押してダウンロードが開始されます．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 電子回路図

![SOBIT LIGHT Circuit](sobit_light/docs/img/sobit_light_circuit.svg)


> [!CAUTION]
> デフォルトのカチャカ充電器は、充電時に100Vの電圧のみ対応しています。

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- ### ロボットの組み立て

TBD

<p align="right">(<a href="#readme-top">上に戻る</a>)</p> -->


### ロボットの特徴
| 項目 | 詳細 |
| --- | --- |
| 最大直線速度 | 0.8[m/s] |
| 最大回転速度 | 0.229[rad/s] |
| ベース最大積載量 | 20[kg] |
| マニピュレータ最大積載量 | 1.0[kg] |
| サイズ (LxWxH) | 400 x 450 x 1000[mm] |
| 重量 | 16.0[kg] |
| リモートコントローラー | PS4 |
| LiDAR | 不明 |
| RGB-D | RealSense D435またはD415（ヘッド，ユニットによる．`head_cam_type:=d435\|d415`）、RealSense D405（ハンド） |
| スピーカー | Jabra Speak 710 |
| マイク | MKE 400 |
| アクチュエータ（アーム） | XM540-W150 ×4（肩ピッチ：XM540-W150 2個を並列駆動（ID2はID3のドライブモードのスレーブ）．肘ピッチ，前腕ロール）、XM430-W350 ×6（肩ロール，手首ピッチ・ロール，ハンド，首ヨー・ピッチ） |
| 電源 | マキタ 6.0Ah 18V |
| PC接続 | USB + 無線（カチャカ） |

モバイルベース「カチャカ」の詳細については、[公式仕様サイト](https://kachaka.zendesk.com/hc/ja/article_attachments/6966050917775)（日本語のみ）をご覧ください。

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 部品リスト（BOM）

> [!NOTE]
> 日本のサイト・値段(円)に更新していく予定です．

| 部品 | 型番 | 数量 | おおよその単価 | 購入先 |
| --- | --- | --- | --- | --- |
| カチャカ | B1A01 | 1 | ¥245,000 | [リンク](https://store.kachaka.life/products/detail/50) |
| カチャカベース | ksh0003 | 1 | ¥13,500 | [リンク](https://store.kachaka.life/products/detail/57) |
| マキタバッテリー | BL1860B | 1 | ¥28,300 | [リンク](https://www.makitatools.com/products/details/BL1860B) |
| マキタアダプター | B0D6R6XSPX | 1 | ¥4,000 | [リンク](https://www.amazon.co.jp/dp/B0D6R6XSPX) |
| ダイナミクセルアクチュエータ | XM430-W350-R | 6 | ¥49,600 | [リンク](https://www.robotis.us/dynamixel-xm430-w350-r/) |
| ダイナミクセルアクチュエータ | XM540-W150-R | 4 | ¥73,600 | [リンク](https://www.robotis.us/dynamixel-xm540-w150-r/) |
| ダイナミクセルフレーム | FR12-S102K セット | 2 | ¥3,200 | [リンク](https://www.robotis.us/fr12-s102k-set) |
| ダイナミクセルフレーム | FR12-H101K セット | 1 | ¥6,900 | [リンク](https://www.robotis.us/fr12-h101k-set/) |
| ダイナミクセルフレーム | FR12-H104K セット | 1 | ¥6,500 | [リンク](https://www.robotis.us/fr12-h104k-set/) |
| ダイナミクセルフレーム | FR13-H101K セット | 1 | ¥11,400 | [リンク](https://www.robotis.us/fr13-h101k-set/) |
| ダイナミクセル U2D2 | 8809052930103 | 1 | ¥5,500 | [リンク](https://www.robotis.us/u2d2/) |
| ダイナミクセル パワーハブ | 8809052930530 | 1 | ¥5,500 | [リンク](https://www.robotis.us/u2d2-power-hub-board-set/) |
| (オプション) USBハブ | B0D1XVNTHJ | 1 | ¥3,700 | [リンク](https://www.amazon.co.jp/dp/B0D1XVNTHJ) |
| (オプション) スピーカー | Jabra Speak 710 | 1 | ¥36,000 | [リンク](https://www.jabra.com/business/speakerphones/jabra-speak-series/jabra-speak-710/) |
| (オプション) マイク | MKE 400 | 1 | ¥30,300 | [リンク](https://www.sennheiser.com/en-ae/catalog/products/microphones/mke-400/mke-400-508898) |
| RealSense（ヘッド） | D415 または D435 | 1 | ¥42,000（D415） | [リンク](https://www.amazon.co.jp/dp/B07JVGRQZT) |
| (オプション) RealSense | D405 | 1 | ¥42,800 | [リンク](https://www.amazon.co.jp/dp/B09JBBHVTY) |
| (オプション) 非常停止ボタン | HW1B-X411R-MAU | 1 | ¥13,600 | [リンク](https://jp.misumi-ec.com/vona2/detail/222000393180/?HissuCode=HW1B-X411R-MAU) |
| (オプション) M5Stack Basic V2.7 | K001-V27 | 1 | ¥6,200 | [リンク](https://shop.m5stack.com/products/esp32-basic-core-lot-development-kit-v2-7) |
| (オプション) ESP32 DevKitC-1-N16R8 | B0DWWY5KTZ | 1 | ¥1,500 | [リンク](https://www.amazon.co.jp/dp/B0DWWY5KTZ) |
| (オプション) ディスプレイ | B01CZL6QIQ | 2 | ¥2,200 | [リンク](https://www.amazon.co.jp/dp/B01CZL6QIQ) |
| スラストローラーベアリング | AXK1104 | 2 | ¥1,800 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000058345/?HissuCode=AXK1106) |
| スラストローラーベアリング | AXK1106 | 1 | ¥1,400 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000058345/?HissuCode=AXK1106) |
| アルミフレーム | HFS5-2020-600 | 1 | ¥1,500 | [リンク](https://jp.misumi-ec.com/vona2/detail/110302683830/?HissuCode=HFS5-2020-600) |
| アルミフレーム | HFS5-2020-100 | 6 | ¥750 | [リンク](https://jp.misumi-ec.com/vona2/detail/110302683830/?HissuCode=HFS5-2020-100) |
| アルミフレーム | HFS5-2020-110 | 1 | ¥750 | [リンク](https://jp.misumi-ec.com/vona2/detail/110302683830/?HissuCode=HFS5-2020-110) |
| ブラケット | HBLFSNK6 | 3 | ¥270 | [リンク](https://jp.misumi-ec.com/vona2/detail/110300442520/?HissuCode=HBLFSNK6) |
| 六角穴付ボルト | CSH-ST-M2-4 | 16 | ¥190 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2-4) |
| 六角穴付ボルト | CSH-ST-M2.5-5 | 54 | ¥60 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-5) |
| 六角穴付ボルト | CSH-ST-M2.5-6 | 16 | ¥180 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-6) |
| 六角穴付ボルト | CSH-ST-M2.5-8 | 34 | ¥110 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-8) |
| 六角穴付ボルト | CSH-ST-M2.5-10 | 10 | ¥180 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-10) |
| 六角穴付ボルト | CSH-ST-M2.5-12 | 16 | ¥180 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-12) |
| 六角穴付ボルト | CSH-ST-M3-5 | 4 | ¥400 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M3-5) |
| 六角穴付ボルト | CSH-ST-M4-15 | 16 | ¥180 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M4-15) |
| 六角穴付ボルト | CSH-ST-M5-8 | 50 | ¥40 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-8) |
| 六角穴付ボルト | CSH-ST-M5-12 | 12 | ¥40 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-12) |
| 六角穴付ボルト | CSH-ST-M5-15 | 8 | ¥350 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-15) |
| 六角穴付ボルト | CSH-ST-M5-20 | 4 | ¥580 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-20) |
| 六角穴付ボルト | CSH-ST-M5-32 | 2 | ¥590 | [リンク](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-32) |
| ナット | LBNR2.5 | 24 | ¥25 | [リンク](https://jp.misumi-ec.com/vona2/detail/110300250540/?HissuCode=LBNR2.5) |
| ナット | LBNR4 | 16 | ¥80 | [リンク](https://jp.misumi-ec.com/vona2/detail/110300250540/?HissuCode=LBNR4) |
| ナット | LBNR5 | 26 | ¥80 | [リンク](https://jp.misumi-ec.com/vona2/detail/110300250540/?HissuCode=LBNR5) |
| 5シリーズ用ナット | HNTT5-5 | 44 | ¥100 | [リンク](https://jp.misumi-ec.com/vona2/detail/110302246150/?HissuCode=HNTT5-5) |
| 電源アダプタプラグジャック | B0BV8XCTC9 | 2 | ¥950 | [リンク](https://www.amazon.co.jp/dp/B0BV8XCTC9) |
| eSUN 黒フィラメント | ePLA+HS175B1KG-2SPOOL-US | 1 | ¥5,200 | [リンク](https://www.amazon.co.jp/dp/B0D7Q1JYZM) |
| (オプション) eSUN 青フィラメント | ePLA+HS175U1KG-US | 1 | ¥2,800 | [リンク](https://www.amazon.co.jp/dp/B0CQT8VKF7) |

おおよその合計金額（オプション含む）: **¥1,175,000**

おおよその合計金額（オプション除く）: **¥1,030,000**

> [!IMPORTANT]
> 販売店によって価格は変動します．最新の価格は各リンク先でご確認ください．

</details>

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- マイルストーン -->
## マイルストーン

- [x] OSS
    - [x] ドキュメンテーションの充実
    - [x] コーディングスタイルの統一
- [x] アクションへの対応

現時点のバッグや新規機能の依頼を確認するために[Issueページ][issues-url] をご覧ください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- 参考文献 -->
## 参考文献

* [Kachaka API](https://github.com/pf-robotics/kachaka-api)
* [Dynamixel Hardware](https://github.com/dynamixel-community/dynamixel_hardware)
* [ROS Jazzy](https://docs.ros.org/en/jazzy/index.html)
* [ros2_control](https://control.ros.org/)
* [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobit_light.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobit_light/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobit_light.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobit_light/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobit_light.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobit_light/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobit_light.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobit_light/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobit_light.svg?style=for-the-badge
[license-url]: LICENSE
