# grinding_nova2s_driver

Dobot Nova 2s の実機用 ros2_control ハードウェアインターフェース
（`grinding_nova2s_driver/Nova2sSystem`）。

- 指令は 29999 に `ServoJ` を周期ごとに送る。
- 状態は 30004 の 8 ms のパケットから読む。

設計・根拠・確かめ方は [`docs/nova2s-driver-design.md`](../docs/nova2s-driver-design.md) にある。

> **実機ではまだ一度も動かしていない。** 確かめたのは、`test/fake_nova2s.cpp` の偽のコントローラを
> 相手にしたときの振る舞いだけである。実機での最初の動作は人の承認ゲートにあたる。

## 送らないもの

`EnableRobot()`・`DisableRobot()`・`ClearError()`・`RequestControl()` は、どの経路からも送らない。

人がペンダントで次のことをしてから起動する。

- TCP/IP 制御モードにする
- 有効化する
- アラームを解除する

29999 はクライアントを1つしか受けない。DobotStudio Pro、Inou Robot Studio の `nova2s` アダプタ、Dobot の
ROS ドライバは閉じておく。

## 使い方

```bash
cp $(ros2 pkg prefix grinding_nova2s_driver)/share/grinding_nova2s_driver/config/nova2s_hardware_template.yaml \
   ~/.config/inou/nova2s_hardware.yaml
$EDITOR ~/.config/inou/nova2s_hardware.yaml     # robot_ip と、FILL_IN の欄

# 読みだけ（雛形は read_only: true）：29999 を開かず、joint_state_broadcaster だけ起動する
ros2 launch grinding_robot_bringup nova2s_bringup.launch.py \
  use_mock_hardware:=false hardware_file:=$HOME/.config/inou/nova2s_hardware.yaml

# アームサーバ（ros2_jtc）からも使う
ros2 launch grinding_arm_server_bridge nova2s_with_arm_server.launch.py \
  use_mock_hardware:=false hardware_file:=$HOME/.config/inou/nova2s_hardware.yaml
```

指令するには、設定ファイルに次のことをする。

- `read_only: false` にする。
- `joint_map_checked_by` と `limits_checked_by` に、確かめた人の名前を書く。

設定ファイルの項目はすべて雛形にコメントがある。ドライバには、ポート番号以外の既定値が無い。

## テスト（機械なし）

```bash
colcon build --packages-select grinding_nova2s_driver
colcon test --packages-select grinding_nova2s_driver && colcon test-result --verbose
```

`test_nova2s_system` は、127.0.0.1 の空いているポートで偽のコントローラを立て、ライフサイクル全体を通す。偽のコントローラが起こせることは次のとおり。

- 応答の遅れ・取りこぼし
- ErrorID
- 30004 の沈黙・遅れ
- アラーム
- ほかからの指令
- 2本目の接続の拒否
- TCP モードでない

どの経路でも上の4つの指令が送られていないことも確かめる。

## 偽のコントローラで起動する

テストと一緒にビルドされる `fake_nova2s_server`（インストールはしない）を立てれば、起動ファイル全体を機械なしで通せる。

```bash
./build/grinding_nova2s_driver/fake_nova2s_server 39999 40004   # 偽物。ロボットではない
# 設定ファイルの robot_ip を 127.0.0.1、dashboard_port を 39999、feedback_port を 40004 にして起動する
```

### 2026-11-05 にこれで確かめたこと

Docker（Humble、hardware_interface 2.54）で行った。アームサーバは inou-robot-studio#495 のブランチである。

- **読み専用**：
  - `joint_state_broadcaster` だけが起動した。
  - コマンドインターフェースは1つも無かった。
  - 偽物は1つも文を受けなかった。
- **指令**：
  - `arm_controller` が active になった。
  - `ros2 action send_goal` で joint1 を 0.2 rad へ動かし、SUCCEEDED で着いた。
- **アームサーバから**：
  - reconcile → PTP 移動が到着まで通った。
  - 移動中の停止で JTC がキャンセルし、ドライバが `Stop()` を送り、15 ms 後に止まったのを見た。ハードウェアは ERROR にならなかった。
  - 次の移動は測った位置から送り直され、到着した。
- **Ctrl-C**：ハードウェアが deactivate され、`Stop()` を送り、止まったのを見た。
- **偽物を殺したとき**：ハードウェアは ERROR → unconfigured になった。
  - controller manager は `arm_controller` を active のまま残し、JTC は動いていない腕のゴールを SUCCEEDED と返した。
  - そのため、ERROR の後は位置と速度を NaN にした。
  - アームサーバは unknown になった（「ROS が数でない位置を言った」）。

### この起動で見つけて直したこと

- 読み専用でコマンドインターフェースを出さないと、記述との食い違いで ros2_control_node が落ちた。今は xacro が、読み専用のときコマンドインターフェースを書かない。
- アームサーバの停止で ERROR になった。JTC のキャンセルが、測った位置への後ろ向きの跳びになるためである。今は止めてほしいという意味に取る（設計 §4 (b2)）。
- ERROR の後に、凍った位置が出続けた。今は NaN にする（設計 §4 (c)）。
