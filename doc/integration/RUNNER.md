# GPU 整合測試

此工具用於驗證 #29 的 Isaac Sim 與 ROS 2 整合流程。測試需使用 NVIDIA GPU 與官方映像 `nvcr.io/nvidia/isaac-sim:6.2.0.1`，不在 CI 執行。GPU 測試結果記錄於 issue #29。

## 啟動模擬

在儲存庫根目錄執行。將範例的 USD 檔案與 prim 路徑換成實際值。

```bash
docker run --rm --gpus all --network host -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/w/config/fastdds.xml \
  -v "$PWD":/w -w /w --entrypoint /isaac-sim/python.sh nvcr.io/nvidia/isaac-sim:6.2.0.1 \
  test/integration/runner.py --usd robot.usd --robot-prim /World/Robot --engine physx --seconds 10
```

| 選項 | 說明 |
|------|------|
| `--usd` | 必填。容器可讀取的 USD 檔案路徑或 URL。 |
| `--robot-prim` | 必填。機器人 prim 的絕對路徑。 |
| `--engine` | `physx` 或 `newton`，預設為 `physx`。 |
| `--seconds` | 以時間軸為準的模擬秒數，預設為 10 秒。 |
| `--headless` / `--no-headless` | 預設不開啟視窗。 |
| `--plugin-toml` | 外掛設定檔路徑，預設為儲存庫根目錄的 `plugin.toml`。 |
| `--kit-arg` | 額外的 Kit 引數，可重複指定，例如 `--kit-arg=--/log/level=info`。 |
| `--timeout` | 播放期間的實際時間上限（秒），預設為 `max(60, 4 * seconds)`。 |

程式依序組合引擎引數、`plugin.toml` 的 `kit_args` 與 `--kit-arg`，啟動 Kit 並確認作用中的物理引擎。接著開啟 USD、確認機器人 prim 存在，並在播放前以 `usd_path` 和 `robot_prim` 呼叫一次 `attach`。Newton 會在播放前啟用 warm-start 回呼。播放前，runner 會啟用 60 Hz 主迴圈頻率限制與固定時間步進，每次更新的模擬時間推進 1/timeCodesPerSecond 秒（USD 舞台設定，常見為 60），與 isaac 主程式一致。最後播放並逐步更新，直到模擬時間達標或發生錯誤。

結束碼為 `0`（成功）、`1`（執行失敗）或 `2`（命令列引數錯誤）。執行結果會在關閉 Kit 前輸出一行 `isaac_ros_io runner: {json}`，其中 `status` 為 `ok` 或 `error`。成功時包含 `sim_time`、`wall_time` 和 `updates`，失敗時包含 `error`。

## 接收 ROS 2 訊息

同一台主機上使用主機網路的容器若採用 Fast DDS 預設設定，會因未共用 `/dev/shm` 而收不到訊息，且兩端都不會顯示錯誤。只要在模擬端套用上方的 UDP 設定檔，接收端就能直接使用原有的 `ros:humble` 設定。請勿使用 `--ipc=host`。見 [#45](https://github.com/ycpss91255-lab/isaac_ros_io/issues/45)。

在模擬播放期間啟動接收端。兩個容器都使用主機網路，且需使用相同的 `ROS_DOMAIN_ID`。若要指定網域，在兩個 `docker run` 命令中都加入相同的 `-e ROS_DOMAIN_ID=<ID>`。

```bash
docker run --rm --network host -v "$PWD":/w ros:humble bash -c 'source /opt/ros/humble/setup.bash && python3 /w/test/integration/ros_receiver.py --seconds 10 --strict'
```

| 選項 | 說明 |
|------|------|
| `--seconds` | 接收的實際秒數，預設為 10 秒。 |
| `--clock-topic` | 時鐘主題，預設為 `/clock`。 |
| `--joint-states-topic` | 關節狀態主題，預設為 `/joint_states`。 |
| `--camera-topic` | 選填。指定後才訂閱相機主題（`sensor_msgs/Image`）。 |
| `--strict` | 任一已訂閱主題未收到訊息時，結束碼為 `1`。 |

JSON 報告以 `duration_sec` 記錄實際接收時間，並在 `topics` 依主題列出 `count`（訊息數）、`stamp_rate_hz`（依訊息時間戳計算的頻率）、`wall_rate_hz`（依實際接收時間計算的頻率）、`first_stamp` / `last_stamp`（首末時間戳）、`non_monotonic`（時間戳倒退次數）及 `names`（排序後的關節名稱清單）。
