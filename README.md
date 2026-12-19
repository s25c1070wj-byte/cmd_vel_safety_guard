# cmd_vel_safety_guard

![test](https://github.com/s25c1070wj-byte/cmd_vel_safety_guard/actions/workflows/test.yml/badge.svg)

移動ロボットへの速度指令（`/cmd_vel_raw`）を受け取り、速度上限クランプ・台形加減速スムージング・`NaN`/`Inf` 異常値遮断・通信途絶時のデッドマン自動停止（ウォッチドッグ）・非常停止ラッチを適用して安全な速度指令（`/cmd_vel`）と診断ステータス（`/safety_status`）を配信する ROS 2 パッケージです。

## 構成

```mermaid
flowchart LR
    RAW["/cmd_vel_raw (Twist)"] --> GUARD["safety_guard"]
    ESTOP["/estop (Bool)"] --> GUARD
    RESET["/reset_estop (Trigger)"] -.サービス.-> GUARD
    GUARD --> CMD["/cmd_vel (Twist)"]
    GUARD --> DIAG["/safety_status (DiagnosticStatus)"]
    DIAG --> MON["safety_monitor"]
    MON --> ALERT["/safety_alert (String)"]
```

## ノードと通信インターフェース

### ノード一覧

| ノード名 | 役割 |
|---|---|
| `safety_guard` | 速度指令の安全フィルタリング、台形加減速制限、タイムアウト停止、非常停止ラッチおよび解除サービスを提供 |
| `safety_monitor` | `/safety_status` を監視し、安全状態が遷移したときにイベント通知を `/safety_alert` へ配信 |

### トピック一覧

| トピック名 | 型 | 方向（ノード） | 説明 |
|---|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | Subscribe (`safety_guard`) | 操縦器やナビゲーション等からの生の速度指令 |
| `/estop` | `std_msgs/msg/Bool` | Subscribe (`safety_guard`) | `true` を受信すると即座に速度 0 へ非常停止しラッチする |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Publish (`safety_guard`) | 安全制限・加減速スムージング適用後の速度指令（既定 20 Hz） |
| `/safety_status` | `diagnostic_msgs/msg/DiagnosticStatus` | Publish (`safety_guard`) / Subscribe (`safety_monitor`) | 安全状態（`IDLE_NO_CMD` / `OK` / `VELOCITY_CLAMPED` / `TIMEOUT_STOP` / `INVALID_CMD_NAN` / `ESTOP_ACTIVE`）と統計値 |
| `/safety_alert` | `std_msgs/msg/String` | Publish (`safety_monitor`) | 状態遷移イベント（例: `OK->TIMEOUT_STOP`、`OK->ESTOP_ACTIVE`） |

### サービス一覧

| サービス名 | 型 | 説明 |
|---|---|---|
| `/reset_estop` | `std_srvs/srv/Trigger` | 非常停止ラッチを解除し、速度 0 から安全に制御を再開する |

### パラメータ一覧（`safety_guard`）

| パラメータ名 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `max_linear_vel` | `double` | `0.5` | 最大並進速度 [m/s]（0 より大きい有限値） |
| `max_angular_vel` | `double` | `1.5` | 最大角速度 [rad/s]（0 より大きい有限値） |
| `max_linear_accel` | `double` | `1.0` | 最大並進加速度 [m/s^2]（急発進・急停止を防ぐランプ制限） |
| `max_angular_accel` | `double` | `3.0` | 最大角加速度 [rad/s^2] |
| `timeout_sec` | `double` | `0.5` | デッドマン・ウォッチドッグのタイムアウト時間 [s] |
| `publish_rate_hz` | `double` | `20.0` | `/cmd_vel` および `/safety_status` の配信周期 [Hz] |

## 実行方法

ビルド後、ワークスペースを読み込んで launch ファイルで 2 つのノードを一括起動します。

```bash
$ source /opt/ros/jazzy/setup.bash
$ source ~/ros2_ws/install/setup.bash
$ ros2 launch cmd_vel_safety_guard safety_guard.launch.py
```

パラメータを変更して起動する例:

```bash
$ ros2 launch cmd_vel_safety_guard safety_guard.launch.py max_linear_vel:=0.3 timeout_sec:=0.8
```

### 動作確認の例

別ターミナルで `/cmd_vel` と `/safety_alert` を監視します。

```bash
$ ros2 topic echo /safety_alert
```

1. 制限を超える速度指令を送ると、`max_linear_vel`（既定 `0.5` m/s）に制限されて配信されます。

```bash
$ ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 0.0}}"
```

2. 指令を止める（`Ctrl+C`）と、`timeout_sec`（既定 `0.5` 秒）後に自動で減速停止し、`TIMEOUT_STOP` が通知されます。

3. 非常停止を発動してラッチし、サービスで解除します。

```bash
$ ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
$ ros2 service call /reset_estop std_srvs/srv/Trigger "{}"
```

### `turtlesim` との連携例

`turtlesim` の速度入力を `/cmd_vel` にリマップすることで、安全リミッターの動作を視覚的に確認できます。

```bash
$ ros2 run turtlesim turtlesim_node --ros-args -r /turtle1/cmd_vel:=/cmd_vel
```

別ターミナルから `/cmd_vel_raw` へ速度を送ると、急加速せず滑らかに加減速し、指令を止めると自動停止します。

## テスト

単体テスト（`pytest`）、ROS 2 リンタ（`ament_copyright`、`ament_flake8`、`ament_pep257`）、および実ノードを起動する結合テスト（`test/test.bash`）を実行できます。

```bash
$ cd ~/ros2_ws
$ colcon test --packages-select cmd_vel_safety_guard --event-handlers console_direct+
$ colcon test-result --verbose
$ bash src/cmd_vel_safety_guard/test/test.bash
```

すべてのテストに通ると、結合テストの最後に `ALL_TESTS_PASSED` が出力されます。

## 動作確認環境・必要なソフトウェア

- OS: Ubuntu 24.04（GitHub Actions `ros:jazzy-ros-base` コンテナで自動テスト済み）
- ROS 2: Jazzy Jalisco
- 標準以外の追加 Python ライブラリ: 不要（ROS 2 標準パッケージ `rclpy`、`geometry_msgs`、`diagnostic_msgs`、`std_msgs`、`std_srvs`、`launch_ros` のみ使用）

## ライセンス

- このソフトウェアパッケージは、3 条項 BSD ライセンスの下、再頒布および使用が許可されます。詳細は [LICENSE](LICENSE) を参照してください。
- © 2026 Dewa Hansana
