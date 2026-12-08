# isaac_ros_io

Isaac Sim 向けの ROS 2 I/O プラグイン。シミュレーションの ROS 2 入出力をすべて
担当する：`/clock`、`/joint_states`、`/joint_command`、およびセンサー（カメラ、LiDAR、IMU）。`isaacsim.ros2.bridge`
の OmniGraph ノードで構築する。isaac repo 自体は ROS を扱わず、play 前に本
プラグインを呼び出す。

NVIDIA Isaac ROS（`isaac_ros_*`）とは別物。

## 特長

- **Isaac Sim 標準の ROS 2 ブリッジ。** すべての ROS 2 トピックに
  `isaacsim.ros2.bridge` の OmniGraph ノードを使用する。Kit 内で
  `rclpy` を読み込まず、独自の ROS ノードも実装しない。
- **既存の出力に ROS を追加。** isaac の Python 出力 API は常に利用できる。
  本プラグインを接続すると ROS 出力が加わる。ROS 出力を使う場合は、イメージの
  ビルド時に isaac の `[plugins]` に本プラグインを記載する。実行時の切り替えに
  使われていた `ISAAC_OUTPUT_MODE` は
  [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597) で削除された。
- **ROS はプラグイン側で管理。** isaac 自体には ROS のコードや設定を含めない。
  トピックと QoS の設定は本リポジトリにあり、DDS プロファイルと ROS の環境設定も
  本リポジトリが担当する。連携インターフェースは `ISAAC_IO_PLUGIN`
  （`attach(stage, robot_prim, config)`）と `plugin.toml` に限られる。
  現時点で Fast DDS プロファイルはシードの `seed/config/fastdds.xml` のみ。
  DDS プロファイルの作業は
  [#27](https://github.com/ycpss91255-lab/isaac_ros_io/issues/27) で追跡している。
  `plugin.toml` にはまだ `[env]` テーブルがない。
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) および
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671) を参照。

## 本プラグインで `/joint_command` を処理する理由

`ROS2SubscribeJointState` を `IsaacArticulationController` に直接接続すると、
速度制限は物理バックエンドに委ねられる。PhysX は警告なしで速度を制限し、
Newton は速度を制限しない。本プラグインはノード間に中継処理を入れ、両方の
バックエンドで同じように指令を処理する。

- **フィールドの選択。** 関節ごとに USD DriveAPI のモードに対応するフィールド
  （`position`、`velocity`、`effort` のいずれか）だけを適用する。受動関節への
  指令を受け取ると、その指令を無視して警告する。駆動関節がなければ、
  グラフに指令の購読ノードは作成されない。
- **速度制限。** 速度制御の関節で、有限かつ非負の
  `physxJoint:maxJointVelocity` が USD に設定されている場合は、正負どちらの
  方向でも上限を超えた指令を上限内に収め、警告を記録する。PhysX と Newton で
  同じ制限処理を行う。
- **単位。** ROS の関節指令は SI 単位を使う。SI 単位で速度を制限した後、
  `metersPerUnit` を使って直動関節の位置と速度の目標値をステージ単位に変換し、
  コントローラーへ書き込む。`effort` の値は換算せずに
  そのまま渡すため、SI になるのはメートル・キログラム単位のステージだけである。

## isaac との連携

本プラグインを含むイメージで想定している連携の流れ：

```mermaid
flowchart TD
    A["Install the plugin by tag at image build time"] --> B["Set env before Kit boots (pending)"]
    B --> C["Launch Kit with kit_args from plugin.toml"]
    C --> D["Load the stage"]
    D --> E["Host calls attach(stage, robot_prim, config) before play"]
    E --> F["Build the core I/O graph"]
    F --> G["Set up sensor publishers when enabled and sensors are found"]
```

isaac および base 側で対応を予定している項目：

- [ycpss91255-lab/isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- [ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)
- [ycpss91255-lab/base#2021](https://github.com/ycpss91255-lab/base/issues/2021)

## 現在の状態

未リリース。プラグインパッケージは `src/isaac_ros_io/` にあり、抽出した
シードコードは `seed/` にある。開発用イメージとスモークテストは利用可能。
目標と検証項目は [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)、
プラグインインターフェースは
[#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6) を参照。

## 依存関係

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` extension

## 関節指令

`/joint_command` は Isaac Sim 標準の `ROS2SubscribeJointState` → `IsaacArticulationController` の接続で指令をそのまま渡す。

- 各関節の USD DriveAPI モードに対応するフィールドだけを送信し、受動関節には指令を送らない。
- ステージの長さ単位がメートル以外の場合、直動関節の位置・速度指令にはステージの単位を使う。コントローラーの文書には m、m/s と記載されているが、実際にはステージの単位で適用される。`/joint_states` は SI 単位で配信される。
- Newton では、USD で設定された `maxJointVelocity` をドライバー側で適用する。非 SI のステージでは、力・トルク指令にステージの単位を使う。

アタッチ時に、メートル以外のステージにある直動関節、Newton が適用しない速度上限、DriveAPI のない受動関節について警告する。物理エンジンの検出はアタッチ時に一度だけ行う。

## 開発

開発用イメージは `ycpss91255-lab/base` テンプレートを使い、NVIDIA 公式イメージ
`nvcr.io/nvidia/isaac-sim:6.2.0.1` をベースにビルドする。ビルドには
`just docker build`、ビルドとスモークテストの実行には `just docker build test` を使う。

## 出典

[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
から [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) に基づいて抽出。
[#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) で `isaac_ros2` から `isaac_ros_io` に改名。

各ファイルの出典対照表は [SOURCE.md](SOURCE.md) を参照してください。

## ライセンス

[Apache-2.0](LICENSE)
