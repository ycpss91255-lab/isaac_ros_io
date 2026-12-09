# isaac_ros_io

Isaac Sim 向けの ROS 2 I/O プラグイン。シミュレーションの ROS 2 入出力をすべて
担当する：`/clock`、`/joint_states`、`/joint_command`、およびセンサー（カメラ、LiDAR、IMU）。`isaacsim.ros2.bridge`
の OmniGraph ノードで構築する。isaac repo 自体は ROS を扱わず、play 前に本
プラグインを呼び出す。

NVIDIA Isaac ROS（`isaac_ros_*`）とは別物。

## 現在の状態

未リリース。開発用イメージとスモークテストは利用可能。`seed/` 以下は isaac から
抽出したシードコードのままで、単独では
実行できない。目標と検証項目は [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)、プラグイン
インターフェースは [#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6) を参照。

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

## Fast DDS プロファイル

- `config/fastdds.xml` — 同一ホスト内（コンテナ間を含む）で使用。組み込み
  トランスポート（SHM を含む）を無効化し、UDPv4 のみを使用する。
- `config/fastdds_tcp_server.xml` — ネットワークをまたぐ通信の Isaac 側（配信側）。
  TCP ポート 42100 で待ち受ける。
- `config/fastdds_tcp_client.xml` — リモートの購読側からサーバーに接続する。
  接続先 `10.2.23.83:42100` は環境固有のため、利用するネットワークに合わせて変更する。

Isaac Sim と通信相手の ROS 2 ノードを起動する前に、各プロセスの環境で
`export FASTRTPS_DEFAULT_PROFILES_FILE=/absolute/path/to/config/<file>.xml` を実行する。
Kit 起動前の Isaac Sim の環境設定（`FASTRTPS_DEFAULT_PROFILES_FILE`、
`LD_LIBRARY_PATH`、`ROS_DISTRO` など）の組み込みは対応待ち。
[ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671) を参照。

## 出典

[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
から [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) に基づいて抽出。
[#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) で `isaac_ros2` から `isaac_ros_io` に改名。

各ファイルの出典対照表は [SOURCE.md](SOURCE.md) を参照してください。

## ライセンス

[Apache-2.0](LICENSE)
