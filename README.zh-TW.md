# isaac_ros_io

Isaac Sim 的 ROS 2 I/O 插件。負責模擬的全部 ROS 2 輸入與輸出：`/clock`、
`/joint_states`、`/joint_command`（依各關節 USD DriveAPI 的模式解讀），以及
感測器（相機、LiDAR、IMU），以 `isaacsim.ros2.bridge` 的 OmniGraph 節點建構。
isaac repo 本身不碰 ROS，在 play 前呼叫本插件。

請勿與 NVIDIA Isaac ROS（`isaac_ros_*`）混淆。

## 目前狀態

尚未發佈。開發映像與冒煙測試已可使用。`seed/` 下仍是從 isaac 抽出的種子程式碼，
無法獨立執行。目標與驗證
項目見 [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)；插件介面見
[#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6)。

## 相依套件

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` extension

## 開發

開發映像透過 `ycpss91255-lab/base` 範本，以 NVIDIA 官方映像
`nvcr.io/nvidia/isaac-sim:6.2.0.1` 為基礎。執行 `just docker build` 建置映像，
或執行 `just docker build test` 建置並執行冒煙測試。

## Fast DDS 設定檔

- `config/fastdds.xml` — 同一主機（含跨容器）。僅使用 UDPv4，
  並停用內建傳輸（含 SHM）。
- `config/fastdds_tcp_server.xml` — 跨網路的 Isaac 發佈端，監聽 TCP 連接埠 42100。
- `config/fastdds_tcp_client.xml` — 遠端訂閱端，連線至伺服器。
  請依實際網路修改特定環境的位址 `10.2.23.83:42100`。

啟動 Isaac Sim 與另一端的 ROS 2 節點之前，請在各程序的環境中執行
`export FASTRTPS_DEFAULT_PROFILES_FILE=/absolute/path/to/config/<file>.xml`。
Isaac Sim 在 Kit 啟動前的環境設定（`FASTRTPS_DEFAULT_PROFILES_FILE`、
`LD_LIBRARY_PATH`、`ROS_DISTRO` 等）仍待處理，見
[ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)。

## 來源

從
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
依據 [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) 抽出。
於 [#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) 由 `isaac_ros2` 改名為 `isaac_ros_io`。

各檔案來源對照表見 [SOURCE.md](SOURCE.md)。

## 授權

[Apache-2.0](LICENSE)
