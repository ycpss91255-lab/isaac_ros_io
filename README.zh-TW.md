# isaac_ros_io

Isaac Sim 的 ROS 2 I/O 插件。負責模擬的全部 ROS 2 輸入與輸出：`/clock`、
`/joint_states`、`/joint_command`，以及
感測器（相機、LiDAR、IMU），以 `isaacsim.ros2.bridge` 的 OmniGraph 節點建構。
isaac repo 本身不碰 ROS，在 play 前呼叫本插件。

請勿與 NVIDIA Isaac ROS（`isaac_ros_*`）混淆。

## 特色

- **使用 Isaac Sim 原生 ROS 2 bridge。** 所有 ROS 2 topic 都使用
  `isaacsim.ros2.bridge` 的 OmniGraph 節點。插件不會在 Kit 內載入
  `rclpy`，也不另外實作 ROS 節點。
- **疊加式輸出。** isaac 的 Python 輸出 API 一直可用。掛上插件後會加上 ROS
  輸出。建置映像時，在 isaac 的 `[plugins]` 列出本插件即可選用 ROS 輸出。
  執行期開關 `ISAAC_OUTPUT_MODE` 已於
  [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597) 移除。
- **ROS 由插件負責。** isaac 本身不含 ROS 程式碼或設定。Topic 與 QoS
  設定都在本儲存庫，DDS profile 與 ROS 環境設定也由本儲存庫負責。
  串接介面只有 `ISAAC_IO_PLUGIN`（`attach(stage, robot_prim, config)`）
  與 `plugin.toml`。目前唯一的 Fast DDS profile 是 `seed/config/fastdds.xml`
  裡的種子版本。DDS profile 的工作由
  [#27](https://github.com/ycpss91255-lab/isaac_ros_io/issues/27) 追蹤。
  `plugin.toml` 目前尚無 `[env]` 表，見
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) 與
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)。

## 為什麼由本插件處理 `/joint_command`

將 `ROS2SubscribeJointState` 直接接到 `IsaacArticulationController` 時，
速度限制由物理後端處理。PhysX 會截限速度但不發出警告，Newton 則不限制速度。
本插件在兩個節點之間加入轉送層，讓兩種後端以相同方式處理命令。

- **欄位選擇。** 轉送層依各關節的 USD DriveAPI 模式，只套用對應欄位
  （`position`、`velocity` 或 `effort`）。收到被動關節的命令時會忽略並發出警告。
  若沒有受驅動的關節，圖中就不會建立命令訂閱節點。
- **速度限制。** 對於以速度控制、且在 USD 設有有限且非負的
  `physxJoint:maxJointVelocity` 的關節，正反方向的命令速度超出上限時，
  轉送層都會截到上限並記錄警告。PhysX 與 Newton 使用相同的截限邏輯。
- **單位。** ROS 關節命令使用 SI 單位。以 SI 單位完成速度截限後，轉送層會
  依 `metersPerUnit` 將直線關節的位置與速度目標換算成 stage 單位，再寫入
  控制器。`effort` 原值直接傳入，
  不做換算，因此只有在公尺、公斤單位的 stage 上才是 SI。

## 與 isaac 串接

包含本插件的映像預計採用以下串接流程：

```mermaid
flowchart TD
    A["Install the plugin by tag at image build time"] --> B["Set env before Kit boots (pending)"]
    B --> C["Launch Kit with kit_args from plugin.toml"]
    C --> D["Load the stage"]
    D --> E["Host calls attach(stage, robot_prim, config) before play"]
    E --> F["Build the core I/O graph"]
    F --> G["Set up sensor publishers when enabled and sensors are found"]
```

isaac 與 base 端尚待完成的項目：

- [ycpss91255-lab/isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- [ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)
- [ycpss91255-lab/base#2021](https://github.com/ycpss91255-lab/base/issues/2021)

## 目前狀態

尚未發佈。插件套件位於 `src/isaac_ros_io/`，抽出的種子程式碼保留在
`seed/`。開發映像與冒煙測試已可使用。目標與驗證項目見
[#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)，插件介面見
[#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6)。

## 相依套件

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` extension

## 關節指令

`/joint_command` 採用 Isaac Sim 內建的 `ROS2SubscribeJointState` → `IsaacArticulationController` 接線，原樣傳遞指令。

- 驅動程式只能傳送符合各關節 USD DriveAPI 模式的欄位，並跳過被動關節。
- 場景以公尺以外的單位建模時，直線關節的位置與速度指令須使用場景單位。控制器文件標示公尺與公尺／秒，實際採用場景單位。`/joint_states` 以 SI 單位發布。
- 使用 Newton 時，驅動程式須自行遵守 USD 設定的 `maxJointVelocity`。場景採用非 SI 單位時，力與扭矩指令須使用場景單位。

掛載時會對非公尺場景中的直線關節、Newton 忽略的速度上限，以及沒有 DriveAPI 的被動關節發出警告。物理引擎僅在掛載時偵測。

## 開發

開發映像透過 `ycpss91255-lab/base` 範本，以 NVIDIA 官方映像
`nvcr.io/nvidia/isaac-sim:6.2.0.1` 為基礎。執行 `just docker build` 建置映像，
或執行 `just docker build test` 建置並執行冒煙測試。

## 來源

從
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
依據 [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) 抽出。
於 [#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) 由 `isaac_ros2` 改名為 `isaac_ros_io`。

各檔案來源對照表見 [SOURCE.md](SOURCE.md)。

## 授權

[Apache-2.0](LICENSE)
