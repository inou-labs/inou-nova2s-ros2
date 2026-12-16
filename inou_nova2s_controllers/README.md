# inou_nova2s_controllers

`inou_nova2s_driver/Nova2sDashboard`（ダッシュボードのハードウェアコンポーネント）の GPIO を、ROS の
サービスとトピックにするコントローラ。

- プラグイン：`inou_nova2s_controllers/DashboardController`
- メッセージとサービス：[`inou_nova2s_msgs`](../inou_nova2s_msgs)

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽のコントローラを相手にしたときの振る舞いだけ
> （`tools/check-dashboard-services.sh`）。

## 名前

コントローラの名前は `*_controller` で終える（例：`nova2s_dashboard_controller`）。
`inou-robot-studio-ros2` の SROS2 の既定の enclave は `rq/*_controller/*Request` を拒むので、名前がそうなっていれば
このサービスを呼べるのは監督ノードだけになる。同じ controller manager に別のコントローラを読み込んで GPIO に書く
経路は、まだ塞いでいない（設計書 §4 (g) の残存リスク。段階2で塞ぐ）。

## パラメータ（既定値なし）

| 名前 | 意味 |
|---|---|
| `dashboard` | ダッシュボードのハードウェアの名前（`<ros2_control name>`）。GPIO の接頭辞 |
| `answer_timeout_s` | 1つの要求の答えを待つ時間。(0, 60]。ハードウェアの `power_timeout_ms` の2倍に余裕を足した値にする（応答と見張り） |
| `safety_state_rate_hz` | `~/safety_state` を出す頻度。(0, 100] |

## サービス

すべて `inou_nova2s_msgs/msg/DashboardResult`（`code`・`meaning`・`value`・`error_id`）で答える。

| サービス | 型 | すること |
|---|---|---|
| `~/enable` | `Power` | `EnableRobot()`。DISABLED（4）からだけ。アラームなし・静止のとき |
| `~/disable` | `Power` | `DisableRobot()`。ENABLE（5）からだけ。アラームなし・静止のとき |
| `~/clear_error` | `Power` | `ClearError()`。アラーム中・静止のときだけ。有効化はしない |
| `~/set_output` | `SetOutput` | デジタル出力を設定し、読み戻す。腕が静止のとき |
| `~/read_output` | `ReadSignal` | デジタル出力を読む（`value` が 0 か 1） |
| `~/read_input` | `ReadSignal` | デジタル入力を読む（`value` が 0 か 1） |

- 腕のハードウェアが active（servo 中）の間は、どれも `ARM_SERVOING` で断る。電源とアラーム解除は、腕を
  inactive にしてから。
- 要求は1つずつ。前の要求が終わる前の要求は `BUSY` で断る（待たせない）。
- 答えが `answer_timeout_s` の内に来なければ `NOT_ANSWERED_BY_HARDWARE`。送られたかどうかは分からない。
- 電源の確かめが時間切れなら `NOT_REACHED`、解除してもアラームが残れば `STILL_IN_ALARM`。どちらも失敗と答えるだけ
  （2026-12-16 ユーザー決定）。

## トピック

`~/safety_state`（`inou_nova2s_msgs/msg/SafetyState`）：30004 のモード・有効・動作中・アラーム・衝突と、
オフセット 1420 の安全状態（アクティブロー。0 は読めない、とする。**実機で未確認**）。

## 端から端までの確かめ（機械なし）

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
docker run --network none ...   # ループバックしか無いところで
tools/check-dashboard-services.sh <ワークスペース>
```

偽のコントローラ（127.0.0.1）を相手に、`robot_state_publisher`・`ros2_control_node`・spawner を立てる。腕と
ダッシュボードの2つのハードウェアコンポーネントで、無効化・有効化・出力・入力・servo 中の拒否をサービスで確かめる。
CI でも走らせる。
