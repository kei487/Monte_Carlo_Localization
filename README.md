# Monte Carlo Localization (MCL)

差動二輪型移動ロボット向けのパーティクルフィルタ（Monte Carlo Localization）パッケージ（ROS 2 Humble）

## システム要件

- **OS**: Ubuntu 22.04 LTS
- **ROS**: ROS 2 Humble Hawksbill
- **言語**: C++17

## インストール

```bash
# ワークスペースに移動
cd ~/your_ws/src

# リポジトリをクローン（または既存のパッケージをコピー）
git clone https://github.com/kei487/Monte_Carlo_Localization.git

# 依存パッケージのインストール
cd ~/your_ws
rosdep install --from-paths src --ignore-src -r -y

# ビルド
colcon build --packages-select Monte_Carlo_Localization

# 環境設定
source install/setup.bash
```

## 使用方法

```bash
ros2 launch Monte_Carlo_Localization mcl.launch.py
```

```bash
# パラメータファイルを指定して起動
ros2 launch Monte_Carlo_Localization mcl.launch.py params_file:=/path/to/custom_params.yaml

# シミュレーション時間を使用
ros2 launch Monte_Carlo_Localization mcl.launch.py use_sim_time:=true

# トピック名をリマップして起動
ros2 launch Monte_Carlo_Localization mcl.launch.py scan_topic:=/livox/scan odom_topic:=/wheel_odom
```

## トピック

### 入力（Subscribers）

| トピック名 | 型 | 説明 |
|-----------|-----|------|
| `/map` | `nav_msgs/msg/OccupancyGrid` | 占有格子地図（map_server等から配信） |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2次元LiDARのスキャンデータ |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 初期位置（RVizの"2D Pose Estimate"） |
| `/odom` | `nav_msgs/msg/Odometry` | ホイールオドメトリ |
| `/imu` | `sensor_msgs/msg/Imu` | IMUデータ（オプション） |

### 出力（Publishers）

| トピック名 | 型 | 説明 |
|-----------|-----|------|
| `/mcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 推定されたロボットの姿勢と共分散 |
| `/particle_cloud` | `geometry_msgs/msg/PoseArray` | パーティクル群（RViz可視化用） |
| `/mcl_likelihood` | `std_msgs/msg/Float32` | センサマッチングの信頼度指標 |

### TF

| 変換 | 説明 |
|------|------|
| `map` → `odom` | MCLによる地図座標系からオドメトリ座標系への変換 |

## パラメータ

| パラメータ名 | 型 | デフォルト | 説明 |
|-------------|-----|-----------|------|
| `particle_count` | int | 500 | パーティクルの個数 |
| `initial_pose_x` | double | 0.0 | 初期位置 X [m] |
| `initial_pose_y` | double | 0.0 | 初期位置 Y [m] |
| `initial_pose_a` | double | 0.0 | 初期位置 Yaw [rad] |
| `update_min_d` | double | 0.2 | フィルタ更新を行う最小移動距離 [m] |
| `update_min_a` | double | 0.5 | フィルタ更新を行う最小回転角度 [rad] |
| `alpha_1` | double | 0.2 | 動作モデルノイズ（回転→回転） |
| `alpha_2` | double | 0.2 | 動作モデルノイズ（並進→回転） |
| `alpha_3` | double | 0.2 | 動作モデルノイズ（並進→並進） |
| `alpha_4` | double | 0.2 | 動作モデルノイズ（回転→並進） |
| `laser_sigma_hit` | double | 0.2 | センサモデルのガウス分布標準偏差 [m] |
| `imu_fusion` | bool | true | IMUデータを使用するか |
| `map_frame` | string | "map" | 地図フレームID |
| `odom_frame` | string | "odom" | オドメトリフレームID |
| `base_frame` | string | "base_link" | ロボットベースフレームID |

## アルゴリズム

### 処理フロー

1. **初期化**: パラメータの初期位置周辺にパーティクルを正規分布で散布
2. **移動判定**: オドメトリ変化量が閾値を超えた場合のみ更新
3. **動作更新**: オドメトリ変化量 + ノイズを各パーティクルに適用
4. **観測更新**: LiDARスキャンと地図のマッチング尤度で重みを更新
5. **リサンプリング**: 低分散リサンプリングで重みに基づきパーティクルを再選択
6. **出力**: 重み付き平均姿勢、共分散、TFをパブリッシュ

### 動作モデル

オドメトリ動作モデルを使用。ノイズパラメータ（alpha_1〜4）で不確かさを表現。

### 観測モデル

各パーティクル位置からのLiDARスキャン点を地図座標に変換し、障害物との一致度を尤度として計算。



## ライセンス

MIT License

Keitaro Nakamura
