# inou-nova2s-ros2

Dobot Nova 2s の ROS 2（Jazzy・Humble）ドライバ。

- [`inou_nova2s_driver`](inou_nova2s_driver/README.md)：ros2_control のハードウェアインタフェース（`inou_nova2s_driver/Nova2sSystem`）。
  29999 に `ServoJ` を周期ごとに送り、30004 の 8 ms のパケットから状態を読む。
  電源・アラーム解除・IO・安全状態は、同じ 29999 を分け合う別のコンポーネント（`Nova2sDashboard`）が GPIO で受ける。
- [`inou_nova2s_controllers`](inou_nova2s_controllers/README.md)：ダッシュボードの GPIO をサービスと
  `~/safety_state` にするコントローラ（`DashboardController`）。
- [`inou_nova2s_msgs`](inou_nova2s_msgs)：そのメッセージとサービス。
- 設計：[`docs/nova2s-driver-design.md`](docs/nova2s-driver-design.md)
- 規約：[AGENTS.md](AGENTS.md)

`inou-powder-grinding-ros2` の `grinding_nova2s_driver` を 2026-12-16 に履歴ごと移し、名前を変えた。
使う側（粉砕の `grinding_robot_description`・`grinding_robot_bringup`、Inou Robot Studio の ROS 2 側）は
このリポジトリを `.repos` で取り込む。

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽のコントローラを相手にしたときの振る舞いだけ。

## テスト（機械なし）

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test && colcon test-result --verbose
tools/check-dashboard-services.sh "$PWD"   # ネットワークの無いコンテナで。CI は tools/ci-dashboard-e2e.sh <distro>
```
