# rabbits_sim

[![CI](https://github.com/rabbits-robotics/rabbits_sim/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_sim/actions/workflows/ci.yml)

機体のファームウェアの代わりに、[rabcl](https://github.com/rabbits-robotics/rabcl) の共通プロトコルで応答する偽ファーム。
実機なしで [rabbits_bridge](https://github.com/rabbits-robotics/rabbits_bridge) から先を動かし、上位コントローラ側が作る指令を rviz で確かめる。

## 構成

```
[gamepad_node / game_client_node]  rabbits_interface
          │ reference_command
          ▼
[robot_bridge]  rabbits_bridge
          │ rabcl の共通プロトコル
          ▼ 擬似端末（ソフトだけで作る仮想シリアル）
[gamma_fake_node]  rabbits_sim
```

| 置き場 | 内容 |
|---|---|
| `gamma_fake_node` | gamma の偽ファーム |
| `PtyLink` | 擬似端末の組を作り、決まったパスにリンクを張る |
| `FakeFirmware` | 共通プロトコルの送受信。機体に依らない |
| `RobotModel` / `GammaModel` | 機体の振る舞い。機体を足すときは `RobotModel` を実装する |
| `config/gamma.yaml` | gamma の定数 |
| `launch/gamma_fake.launch.py` | 偽ファームだけを起動する |

## インターフェース

### gamma_fake_node

ROS のトピックは持たない。擬似端末を通して bridge と話す。

| パラメータ | 既定 | 内容 |
|---|---|---|
| `link_path` | `/tmp/gamma_fake` | 擬似端末へのリンク。bridge の `device` に渡す |
| `tick_hz` | 100 | 応答の周期 |
| `leg.*` / `neck.*` / `wheel.*` / `chassis.*` / `watchdog_s` | （必須） | gamma の定数。`config/gamma.yaml` を渡す |
| `linkage.*` | （必須） | 脚リンクの寸法。rabbits_description の `config/gamma_linkage.yaml` を渡す |

## 使い方

通しで動かすときは [rabbits_bringup](https://github.com/rabbits-robotics/rabbits_bringup) の launch を使う。

```bash
ros2 launch rabbits_bringup gamma_sim.launch.py
```

偽ファームと bridge を手で起動するとき:

```bash
ros2 launch rabbits_sim gamma_fake.launch.py               # /tmp/gamma_fake ができる
ros2 run rabbits_bridge robot_bridge_node --ros-args --params-file $(ros2 pkg prefix rabbits_bridge)/share/rabbits_bridge/config/gamma.yaml -p device:=/tmp/gamma_fake
ros2 topic echo /joint_states --once
```

## ビルド・テスト

```bash
colcon build --packages-up-to rabbits_sim
colcon test --packages-select rabbits_sim
colcon test-result --verbose
```

## 運用上の注意

- `config/gamma.yaml` は、gamma のファームウェアの制御定数と対で更新する
- 偽ファームを再起動したら、bridge も再起動する。擬似端末が変わるため。bridge だけの再起動は、偽ファームを止めずにできる
- 偽ファームは IMU を出さない。`firmware_id` は実機と別の値を返すので、どちらにつながっているかを区別できる

## 設計方針

- 実機と同じ経路を通す。bridge から見てシリアルの先が偽ファームに替わるだけにし、実機に切り替えるときは `device` を替えるだけで済むようにする
- 機体の振る舞いは、ファームウェアと同じ rabcl の部品（車輪の速度分配、脚の姿勢とランプ、ジンバル、途絶監視）で作る。式を写さず同じコードを使い、実機と食い違わないようにする
- モータは即応答にする。確かめたいのは上位コントローラ側が作る指令で、モータの応答ではないため
- 擬似端末は偽ファームが持ち続ける。bridge が再起動しても、つなぎ直せるようにするため
- 必須のパラメータが無ければ、エラーで終わる。既定値で黙って動かさない

設計の経緯は [docs/](./docs/) にある。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
