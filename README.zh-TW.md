# isaac_ros_io

Isaac Sim 的 ROS 2 I/O 外掛程式，負責模擬的所有 ROS 2 輸入與輸出。
它透過 `isaacsim.ros2.bridge` 的 OmniGraph 節點串接
`/clock`、`/joint_states`、`/joint_command` 與感測器 I/O（相機、LiDAR、IMU）。
isaac 主程式會在開始播放前呼叫此外掛程式。

本專案與 NVIDIA Isaac ROS（`isaac_ros_*`）是不同的專案。

## 功能

- **Isaac Sim 原生 ROS 2 橋接。** 所有 ROS 2 主題都使用
  `isaacsim.ros2.bridge` 的 OmniGraph 節點。外掛程式不會在 Kit 內載入
  `rclpy`，也不會實作獨立的 ROS 節點。
- **額外提供 ROS 輸出。** isaac 的 Python 輸出 API 一直可用。
  掛載此外掛程式後會增加 ROS 輸出。預計在建置映像時，透過在 isaac 的
  `[plugins]` 中列出此外掛程式來選用 ROS 輸出，仍待
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) 與
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021) 完成。
  執行階段開關 `ISAAC_OUTPUT_MODE` 已在 [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597) 移除。
- **ROS 由外掛程式負責。** isaac 本身不含 ROS 程式碼或設定。
  ROS 主題、QoS、DDS 設定檔與 ROS 環境設定均由本儲存庫管理。
  整合介面限於 `ISAAC_IO_PLUGIN`（`attach(stage, robot_prim, config)`）
  與 `plugin.toml`。Fast DDS 設定檔位於 `config/`（見
  [Fast DDS 設定檔](#fast-dds-設定檔)）。
  `plugin.toml` 尚未包含 `[env]` 表格（見
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) 與
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)）。

## 關節命令

`/joint_command` 使用 Isaac Sim 內建的
`ROS2SubscribeJointState` → `IsaacArticulationController` 連線。
命令原樣傳遞，外掛程式不會篩選、限制或轉換命令。
若沒有非被動關節，OmniGraph 便不會建立命令訂閱節點與關節組控制器節點。

對於下列情況，外掛程式只會在掛載時記錄警告。
目前使用的物理引擎僅在掛載時偵測一次。

- 若場景的 `metersPerUnit` 與 1 不相等（以數值是否接近判定），
  且關節組包含移動關節，`IsaacArticulationController` 似乎會以場景單位
  套用移動關節的位置與速度目標值。`/joint_states` 則以 SI 單位發布。
- 若目前使用 Newton，且關節在 USD 中明確設定了有限且非負的
  `physxJoint:maxJointVelocity`，Newton 似乎未套用這項上限。
  PhysX 會套用。
- 被動關節沒有 `DriveAPI`，因此不會回應 `/joint_command`。

驅動程式只能傳送與各關節 USD 驅動模式相符的欄位
（`position`、`velocity` 或 `effort`），並須略過被動關節。
若場景不以公尺為單位，驅動程式必須以場景單位傳送移動關節的位置與速度目標值。
若場景不採用 SI 單位，驅動程式必須以場景的力與扭矩單位傳送 `effort`。

## 已知的上游問題

1. `IsaacArticulationController` 以場景單位套用移動關節的位置與速度指令，
   但文件標示的單位分別是 m 與 m/s。
   當 `metersPerUnit = 0.01` 時，0.5 m/s 的指令會以 0.005 m/s 套用，
   0.3 m 的指令則會以 0.003 m 套用。PhysX 和 Newton 都會出現這個情況。
   NVIDIA 確認文件與程式碼對移動關節單位的定義不一致，並表示會修正。
   請使用以公尺為單位的場景（`metersPerUnit = 1`）。
   （[#54](https://github.com/ycpss91255-lab/isaac_physics_test/issues/54)、
   [IsaacSim#977](https://github.com/isaac-sim/IsaacSim/issues/977)）
2. Newton 不會套用已設定的 `maxJointVelocity`。Newton 會從 USD 讀取
   12.56 rad/s 的上限，但下達 20 rad/s 的指令後，速度在 Newton 上穩定於
   20.00 rad/s，在 PhysX 上則穩定於 12.56 rad/s。
   NVIDIA 已重現此問題，並確認 Newton 的 MuJoCo 求解器不支援
   `joint_velocity_limit`。NVIDIA 會在文件中說明此限制並新增警告。
   是否強制套用此上限仍未決定。PhysX 會限制速度而不發出提示。
   使用 Newton 時，暫時的因應方式是在自己的控制器或驅動程式中限制速度指令，
   或使用驅動元件的施力上限或阻尼。請勿依賴 Newton 的 `maxJointVelocity`。
   （[#55](https://github.com/ycpss91255-lab/isaac_physics_test/issues/55)、
   [IsaacSim#978](https://github.com/isaac-sim/IsaacSim/issues/978)）
3. OmniGraph 擴充套件必須在 Kit 啟動時啟用。若在執行期間才啟用，
   OmniGraph USD 結構描述就不會出現在 USD 結構描述登錄中，導致圖形無法建立。
   NVIDIA 已關閉上游議題，且不會修正。Isaac Lab 在 3.1 版將 Kit 啟動方式標為棄用，並於 3.2 版移除。
   `plugin.toml` 已設定在啟動時啟用這些擴充套件。若缺少結構描述，`attach` 會在設定圖形前停止，並在錯誤訊息中說明修正方式。
   （[IsaacLab#9133](https://github.com/isaac-sim/IsaacLab/issues/9133)、
   [#43](https://github.com/ycpss91255-lab/isaac_ros_io/issues/43)）

第 1、2 項都已用最小重現範例重現並回報上游，NVIDIA 已確認這兩個問題。
驗證結果記錄於上述 isaac_physics_test 議題。
針對第 1、2 項，外掛程式保留內建連線，只會發出警告。
這項決定記錄於 [#31](https://github.com/ycpss91255-lab/isaac_ros_io/issues/31)。

## 與 isaac 整合

下圖顯示內含此外掛程式的映像預定採用的整合流程。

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

isaac 與 base 端尚有以下待辦事項。

- 在 isaac 端建置映像時，依標籤安裝外掛程式。
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433)
- 在 base 範本端建置映像時，依標籤安裝外掛程式。
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021)
- 從 `plugin.toml` 讀取 `kit_args` 與進入點。匯入路徑也在同一議題中討論。
  [isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- 在 Kit 啟動前套用外掛程式的環境變數。
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)

## 目前狀態

尚未正式發布。外掛程式套件位於 `src/isaac_ros_io/`，
擷取出的種子程式碼位於 `seed/`。開發映像與冒煙測試（smoke test）均已可用。
目標與驗證項目見 [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)，
外掛程式介面見 [#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6)。

## 相依項目

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` 擴充功能

## 開發

開發映像透過 `ycpss91255-lab/base` 範本使用 NVIDIA 官方的
`nvcr.io/nvidia/isaac-sim:6.2.0.1` 映像。執行 `just docker build`
可建置映像，執行 `just docker build test` 則會建置映像並執行冒煙測試（smoke test）。

需要 GPU 的整合測試執行方式見 [doc/integration/RUNNER.md](doc/integration/RUNNER.md)（僅 zh-TW）。

## Fast DDS 設定檔

- `config/fastdds.xml` — 同一主機（含跨容器）。僅使用 UDPv4，
  並停用內建傳輸（含 SHM）。
- `config/fastdds_tcp_server.xml` — 跨網路的 Isaac 發佈端，監聽 TCP 連接埠 42100。
- `config/fastdds_tcp_client.xml` — 遠端訂閱端，連線至伺服器。
  請依實際網路修改特定環境的位址 `10.2.23.83:42100`。

在同一台主機上，若 Isaac Sim 與 ROS 2 容器皆使用主機網路與 Fast DDS
預設設定，雙向都收不到資料。Fast DDS 會選用共享記憶體（SHM）傳輸，
但容器之間並未共用 `/dev/shm`。`ros2 topic list` 仍會列出主題，
兩端也都不會記錄錯誤。見 [#45](https://github.com/ycpss91255-lab/isaac_ros_io/issues/45)。

在 Kit 啟動前，於 Isaac Sim 程序的環境中將 `FASTRTPS_DEFAULT_PROFILES_FILE`
設為 `config/fastdds.xml` 的絕對路徑。ROS 2 端維持原有設定即可透過 UDP
雙向通訊。若無法變更 Isaac Sim 的啟動方式，請改在 ROS 2 端啟動節點前設定此變數。

請避免使用 `--ipc=host`。主機的 `/dev/shm` 若留有
`carb-RStringInternals-*` 區段，可能導致 Kit 啟動失敗。即使共用
`/dev/shm`，區段的權限也可能使 Isaac Sim 無法讀取由其他 UID 擁有的 SHM 區段。

若使用 TCP，請在啟動 Isaac Sim 與 ROS 2 節點前，於各程序的環境中將
`FASTRTPS_DEFAULT_PROFILES_FILE` 設為對應的伺服器或用戶端設定檔的絕對路徑。

待支援在 Kit 啟動前設定環境變數後，外掛程式會透過 `plugin.toml` 的
`[env]` 表格指定 UDP 設定檔。見 [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)。

## 來源

依 [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) 從 [ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a) 擷取，並於 [#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) 從 `isaac_ros2` 改名為 `isaac_ros_io`。

各檔案的來源見 [SOURCE.md](SOURCE.md)。

## 授權條款

[Apache-2.0](LICENSE)
