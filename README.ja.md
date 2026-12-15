# isaac_ros_io

Isaac Sim 用の ROS 2 I/O プラグインです。シミュレーションのすべての
ROS 2 入出力を担い、`isaacsim.ros2.bridge` の OmniGraph ノードを通じて
`/clock`、`/joint_states`、`/joint_command`、
センサー I/O（カメラ、LiDAR、IMU）を接続します。
isaac ホストは再生前にこのプラグインを呼び出します。

NVIDIA Isaac ROS（`isaac_ros_*`）とは別のプロジェクトです。

## 機能

- **Isaac Sim ネイティブの ROS 2 ブリッジ。** すべての ROS 2 トピックに
  `isaacsim.ros2.bridge` の OmniGraph ノードを使用します。プラグインは
  Kit 内で `rclpy` を読み込まず、独立した ROS ノードも実装しません。
- **ROS 出力の追加。** isaac の Python 出力 API は常に利用できます。
  このプラグインをアタッチすると ROS 出力が追加されます。イメージのビルド時に
  isaac の `[plugins]` にプラグインを指定して ROS 出力を選択する予定です。
  対応は [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) と
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021) の完了待ちです。
  実行時の切り替えスイッチ `ISAAC_OUTPUT_MODE` は
  [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597) で削除されました。
- **ROS はプラグイン側で管理。** isaac 自体には ROS のコードや設定がありません。
  ROS のトピック、QoS、DDS プロファイル、ROS の環境設定はこのリポジトリで管理します。
  連携インターフェースは `ISAAC_IO_PLUGIN`
  （`attach(stage, robot_prim, config)`）と `plugin.toml` に限られます。
  Fast DDS プロファイルは `config/` にあります（
  [Fast DDS プロファイル](#fast-dds-プロファイル) を参照）。
  `plugin.toml` にはまだ `[env]` テーブルがありません（
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) と
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671) を参照）。

## ジョイントコマンド

`/joint_command` は Isaac Sim 組み込みの
`ROS2SubscribeJointState` → `IsaacArticulationController` の接続を使用します。
コマンドはそのまま渡され、プラグインによるフィルタリング、上限適用、変換は行いません。
受動ジョイント以外のジョイントがない場合、OmniGraph にはコマンドの購読ノードも
アーティキュレーションコントローラーのノードも作成されません。

次の場合、プラグインはアタッチ時に警告をログに記録するだけです。
使用中の物理エンジンは、アタッチ時に一度だけ検出します。

- ステージの `metersPerUnit` が 1 と異なり（数値の近さで判定）、
  アーティキュレーションに直動ジョイントがある場合、
  `IsaacArticulationController` は直動ジョイントの位置と速度の目標値を
  ステージ単位で適用するように見えます。`/joint_states` は SI 単位で配信されます。
- Newton が使用され、ジョイントに有限かつ非負の `physxJoint:maxJointVelocity` が
  USD で明示的に設定されている場合、Newton はその上限を適用しないように見えます。
  PhysX は適用します。
- 受動ジョイントには `DriveAPI` がなく、`/joint_command` に応答しません。

ドライバーは、各ジョイントの USD 駆動モードに対応するフィールド
（`position`、`velocity`、`effort` のいずれか）のみを送信し、
受動ジョイントを対象から外す必要があります。
メートル単位でないステージでは、直動ジョイントの位置と速度の目標値を
ステージ単位で送信する必要があります。SI 単位でないステージでは、
`effort` をステージの力とトルクの単位で送信する必要があります。

## 既知のアップストリームの問題

1. `IsaacArticulationController` は直動ジョイントの位置と速度の指令値を
   ステージ単位で適用します。ドキュメントに記載されている単位は、それぞれ m と m/s です。
   `metersPerUnit = 0.01` の場合、0.5 m/s の指令は 0.005 m/s、
   0.3 m の指令は 0.003 m として適用されます。PhysX と Newton の両方で発生します。
   NVIDIA は、直動ジョイントの単位についてドキュメントとコードが
   一致していないことを確認し、修正する予定だと回答しました。
   メートル単位のステージ（`metersPerUnit = 1`）を使用してください。
   （[#54](https://github.com/ycpss91255-lab/isaac_physics_test/issues/54)、
   [IsaacSim#977](https://github.com/isaac-sim/IsaacSim/issues/977)）
2. Newton は設定された `maxJointVelocity` を適用しません。Newton は USD から
   12.56 rad/s の上限を読み取りますが、20 rad/s を指令すると、速度は Newton では
   20.00 rad/s、PhysX では 12.56 rad/s に落ち着きます。
   NVIDIA はこの問題を再現し、Newton の MuJoCo ソルバーが
   `joint_velocity_limit` に対応していないことを確認しました。
   NVIDIA はこの制限をドキュメントに記載し、警告を追加する予定です。
   上限を強制するかどうかは未定です。PhysX は通知なしで速度を制限します。
   Newton での暫定的な回避策として、ご自身のコントローラーまたはドライバーで
   速度指令を制限するか、ドライブの出力上限または減衰を使用してください。
   Newton では `maxJointVelocity` に頼らないでください。
   （[#55](https://github.com/ycpss91255-lab/isaac_physics_test/issues/55)、
   [IsaacSim#978](https://github.com/isaac-sim/IsaacSim/issues/978)）
3. OmniGraph 拡張は Kit の起動時に有効にする必要があります。実行時に有効にしても、
   OmniGraph の USD スキーマが USD スキーマレジストリに登録されず、グラフを作成できません。
   NVIDIA は修正しない方針でアップストリームの issue をクローズしました。Isaac Lab では Kit を使う起動方式が 3.1 で非推奨となり、3.2 で削除されます。
   `plugin.toml` はこれらの拡張を起動時に有効にします。スキーマが見つからない場合、`attach` はグラフを設定する前に停止し、エラーメッセージで対処方法を示します。
   （[IsaacLab#9133](https://github.com/isaac-sim/IsaacLab/issues/9133)、
   [#43](https://github.com/ycpss91255-lab/isaac_ros_io/issues/43)）

項目 1 と 2 は最小構成の例で再現してアップストリームに報告し、NVIDIA が両方の問題を確認しました。
検証結果は、上記の isaac_physics_test の issue に記録されています。
項目 1 と 2 について、プラグインは組み込みの接続を維持し、警告のみを出します。
この判断は [#31](https://github.com/ycpss91255-lab/isaac_ros_io/issues/31) に記録されています。

## isaac との連携

下図は、このプラグインを含むイメージで予定している連携の流れです。

```mermaid
flowchart TD
    A["Install the plugin by tag at image build time (pending: isaac#433, base#2021)"]
    A --> B["Set env before Kit boots (pending: isaac#671)"]
    B --> C["Launch Kit with kit_args from plugin.toml and resolve the entry point from plugin.toml (pending: isaac#670)"]
    C --> D["Make the plugin importable (import path) (pending: isaac#670 discussion)"]
    D --> E["Load the stage"]
    E --> F["Host calls attach(stage, robot_prim, config) before play"]
    F --> G["Build the core I/O graph"]
    G --> H["Set up sensor publishers when enabled and sensors are found"]
```

isaac 側と base 側には、以下の対応が残っています。

- isaac 側でイメージをビルドする際に、タグを指定してプラグインをインストールする。
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433)
- base テンプレート側でイメージをビルドする際に、
  タグを指定してプラグインをインストールする。
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021)
- `plugin.toml` から `kit_args` とエントリーポイントを読み取る。
  インポートパスも同じ issue で議論中。
  [isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- Kit の起動前にプラグインの環境変数を適用する。
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)

## 現在の状況

正式リリース前です。プラグインパッケージは `src/isaac_ros_io/` にあり、
抽出元のシードコードは `seed/` にあります。
開発用イメージとスモークテストが利用できます。
目標と検証項目は [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)、
プラグインインターフェースは [#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6) を参照してください。

## 依存関係

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` 拡張機能

## 開発

開発用イメージは `ycpss91255-lab/base` テンプレートを通じて
NVIDIA 公式の `nvcr.io/nvidia/isaac-sim:6.2.0.1` イメージを使用します。
`just docker build` でイメージをビルドできます。
`just docker build test` ではビルド後にスモークテストを実行します。

GPU が必要な統合テストの実行方法は [doc/integration/RUNNER.md](doc/integration/RUNNER.md)（繁体字中国語）を参照してください。

## Fast DDS プロファイル

- `config/fastdds.xml` — 同一ホスト内（コンテナ間を含む）で使用。組み込み
  トランスポート（SHM を含む）を無効化し、UDPv4 のみを使用する。
- `config/fastdds_tcp_server.xml` — ネットワークをまたぐ通信の Isaac 側（配信側）。
  TCP ポート 42100 で待ち受ける。
- `config/fastdds_tcp_client.xml` — リモートの購読側からサーバーに接続する。
  接続先 `10.2.23.83:42100` は環境固有のため、利用するネットワークに合わせて変更する。

同じホスト上の Isaac Sim と ROS 2 コンテナがホストネットワークと
Fast DDS の既定設定を使うと、どちらの方向にもデータが届きません。
Fast DDS は共有メモリ（SHM）トランスポートを選びますが、コンテナ間で
`/dev/shm` は共有されません。`ros2 topic list` にはトピックが表示され、
どちらもエラーを出力しません（
[#45](https://github.com/ycpss91255-lab/isaac_ros_io/issues/45) を参照）。

Kit の起動前に、Isaac Sim プロセスの環境変数 `FASTRTPS_DEFAULT_PROFILES_FILE`
に `config/fastdds.xml` の絶対パスを設定してください。ROS 2 側の設定を変えずに
UDP で双方向に通信できます。Isaac Sim の起動方法を変更できない場合は、
ROS 2 側でノードを起動する前にこの環境変数を設定してください。

`--ipc=host` の使用は避けてください。ホストの `/dev/shm` に
`carb-RStringInternals-*` セグメントが残っていると、Kit の起動に失敗することが
あります。`/dev/shm` を共有しても、セグメントの権限によっては Isaac Sim が
別の UID の所有する SHM セグメントを読み取れません。

TCP を使用する場合は、Isaac Sim と ROS 2 ノードを起動する前に、
各プロセスの環境変数 `FASTRTPS_DEFAULT_PROFILES_FILE` に対応する
サーバーまたはクライアントのプロファイルの絶対パスを設定してください。

Kit の起動前に環境変数を設定できるようになり次第、プラグインは
`plugin.toml` の `[env]` テーブルで UDP プロファイルを指定します（
[isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671) を参照）。

## 由来

[issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) に従って、
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
から抽出しました。その後、[#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) で
`isaac_ros2` から `isaac_ros_io` に改名しました。

ファイルごとの出典は [SOURCE.md](SOURCE.md) を参照してください。

## ライセンス

[Apache-2.0](LICENSE)
