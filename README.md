# inou-nova2s-ros2

Dobot Nova 2s の ROS 2（Jazzy・Humble）ドライバ。

- [`inou_nova2s_driver`](inou_nova2s_driver/README.md)：ros2_control のハードウェアインタフェース（`inou_nova2s_driver/Nova2sSystem`）。
  29999 に `ServoJ` を周期ごとに送り、30004 の 8 ms のパケットから状態を読む。
- 設計：[`docs/nova2s-driver-design.md`](docs/nova2s-driver-design.md)
- 規約：[AGENTS.md](AGENTS.md)

`inou-powder-grinding-ros2` の `grinding_nova2s_driver` を 2026-12-16 に履歴ごと移し、名前を変えた。
使う側（粉砕の `grinding_robot_description`・`grinding_robot_bringup`、Inou Robot Studio の ROS 2 側）は
このリポジトリを `.repos` で取り込む。

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽のコントローラを相手にしたときの振る舞いだけ。

## テスト（機械なし）

```bash
colcon build --packages-select inou_nova2s_driver --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select inou_nova2s_driver && colcon test-result --verbose
```
