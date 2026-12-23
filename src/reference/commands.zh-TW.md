<!--
Translation Metadata:
- Source file: commands.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 指令參考

AutoSDV 儲存庫的每一個 `just` recipe。請從儲存庫根目錄執行它們。

```bash
just              # 每個 recipe，模組會展開
just bag          # 單一模組的 recipe
just bag play     # 模組中的 recipe；`just bag::play` 相同
```

大多數 recipe 會載入環境並包裝一道指令。它們位於 [`justfile`]([[ autosdv_src ]]/justfile)、`just/*.just` 與 [`demo/justfile`]([[ autosdv_src ]]/demo/justfile)。寫成 `KEY:=VALUE` 的參數會傳給啟動檔。如何新增模組，見 `justfile` 開頭的註解。

| 模組 | 涵蓋 |
|--------|--------|
| [`arbiter`](#arbiterrc-覆寫韌體) | RC 覆寫仲裁板的韌體 |
| [`aruco-map`](#aruco-map標記地圖) | 把 ArUco 板測繪成地圖 |
| [`bag`](#bag錄製與播放) | rosbag 錄製、播放與建圖 |
| [`calibration`](#calibration現場校正) | 速度階梯、馬達擬合、煞車與偵測器報告 |
| [`control`](#control控制系統測試) | 控制測試啟動與預錄軌跡 |
| [`coss`](#cosscoss-park-場景) | COSS Park 錄製資料與它的兩種模擬 |
| [`demo`](#demo端到端執行的場景) | 端到端重播、報告、定位基準測試 |
| [`map`](#map地圖建立與驗證) | 建圖行駛、點雲、lanelet 與網格地圖、對地圖重播 |
| [`sim`](#sim模擬) | 路徑規劃模擬器與 RC 模擬器 |
| [`tool`](#tool開發與監控) | RViz、PlotJuggler、行駛監控器、手動控制 |
| [`twin`](#twinisaac-sim-數位分身) | 車 A 在 Isaac Sim 中的數位分身 |
| [`waypoint`](#waypoint路徑點追蹤) | 以 ArUco 定位跟隨路線 |

## 根層級 recipe

| Recipe | 作用 |
|--------|------|
| `just build` | 建置 `src/` 中的每個套件 |
| `just test` | 執行測試並印出結果 |
| `just clean` | 詢問後刪除 `build/`、`install/` 與 `log/` |
| `just launch "ARGS"` | 啟動完整系統；`vehicle_id:=<car>` 是必填的 |
| `just checkout` | 把每個子模組設為它記錄的提交，並移動不相符的那些 |
| `just setup` | 執行互動式安裝程式 [`./setup.sh`]([[ autosdv_src ]]/setup.sh) |
| `just setup-autoware-data` | 把 Autoware 的模型樹鏡射到可寫入的 `data/autoware_data` |
| `just engines` | 取回為這塊板子發佈的 TensorRT 引擎，沒有就建置 |
| `just build-engines` | 在本機建置 TensorRT 引擎 |
| `just export-engines` | 把這塊板子的引擎打包，供發佈使用 |

### `just build`

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release --cargo-args --release
```

在那之前，這個 recipe 會檢查 Python 環境、選擇驅動程式能執行且認得這顆 GPU 的 CUDA 工具鏈（`CUDA_HOME` 可覆寫這項選擇），並清除以另一套工具鏈設定的套件的建置結果。

若要手動建置單一套件，請保留所有這些旗標，並加上 `--packages-select <package>`。少了 `--cargo-args --release`，CUDA NDT 匹配器會以未最佳化的方式建置，每次掃描約需 80 ms，而不是 5 ms。

### `just launch`

```bash
just launch vehicle_id:=car_b
just launch "vehicle_id:=car_b use_gnss:=true"
```

它執行的指令與所有參數，見[在車上執行](../running/on-the-vehicle.md#啟動參數)。

### TensorRT 引擎

感知節點第一次啟動時，會把它的 ONNX 模型編譯成 TensorRT 引擎，每個模型需要數分鐘。引擎相關的 recipe 會在第一次啟動之前先完成這件事。

`just build-engines` 會建置五個模型：CenterPoint tiny、YOLOX 相機偵測器，以及三個號誌燈模型。`just engines` 由安裝程式執行，它會先尋找與這塊板子相符的已發佈引擎。

- 引擎專屬於特定的 GPU 與 TensorRT 版本。請在目標板子上執行這個 recipe，並在 Autoware 或 JetPack 升級之後再執行一次。
- Autoware 把引擎存放在模型旁邊。如果該目錄不可寫入，每次啟動都會重新編譯。
- 在 amd64 上，Autoware 會丟棄以不同修補版本的 TensorRT 建置的引擎。`just build-engines` 會比較兩個版本並提出警告；安裝步驟 `tensorrt-runtime` 會安裝相符的版本。

## `arbiter`：RC 覆寫韌體

需要 PlatformIO（`./setup.sh --run --only platformio`）。

| Recipe | 作用 |
|--------|------|
| `just arbiter test` | 主機上的單元測試，不需要板子 |
| `just arbiter build` | 為 XIAO RP2350 交叉編譯 |
| `just arbiter flash` | 透過 USB 燒錄。第一次請在插上板子時按住 BOOT |
| `just arbiter monitor` | USB 序列日誌，每次模式改變一行 |
| `just arbiter clean` | 移除建置產物 |

同一套邏輯的第二種建置，使用 Zephyr 與 nano-ros，其 recipe 有 `nros-setup`（約 1 GB，一次即可）、`nros-build`、`nros-flash`、`nros-clean`、`nros-sim`（Wokwi）與 `nros-qemu`。

## `aruco-map`：標記地圖

以車上的 ZED 測繪 ArUco 板。這裡沒有任何東西會駕駛車輛。

| Recipe | 作用 |
|--------|------|
| `just aruco-map survey ORIGIN_ID [DIR] [--align]` | 手動駛過每一塊板；按 Ctrl-C 後以板 `ORIGIN_ID` 的座標系解出地圖 |
| `just aruco-map scan ORIGIN_ID [DIR]` | 不帶 `--align` 的測繪 |
| `just aruco-map save` | 不停止進行中的掃描，直接求解並寫出 |
| `just aruco-map align [DIR]` | 選用：把地圖轉到起點框的座標系 |
| `just aruco-map solve [DIR] [--origin ID]` | 重新求解錄製的掃描，不需要車 |
| `just aruco-map check [DIR]` | 手動駕駛並觀察定位 |

`DIR` 在測繪時是新的 `surveys/<date>_<time>`，在其他 recipe 中是 `surveys/latest`。請傳入 `vehicle_id:=<car>` 以使用該車的校正。

## `bag`：錄製與播放

| Recipe | 作用 |
|--------|------|
| `just bag record` | 把 [`scripts/rosbag/outdoor_topics.txt`]([[ autosdv_src ]]/scripts/rosbag/outdoor_topics.txt) 中的主題錄到 `rosbags/outdoor_<date>_<time>` |
| `just bag record-proof [OUT]` | 以數位分身也會錄製的主題清單錄製一次執行 |
| `just bag play` | 以 `--clock` 播放最新的 `rosbags/outdoor_*` |
| `just bag map VEHICLE_ID [BAG] [ARGS]` | 以 GLIM 建立點雲地圖；除非給了 `BAG`，否則使用最新的錄製 |

錄製的內容見[資料集與 Rosbag](../running/datasets.md#你的錄製)。`bag map` 適用於搭載 VLP-16 或 Robin-W 的車，並寫出 `<BAG>_glim/raw_map.pcd`。

## `calibration`：現場校正

以沒有規劃器的腳本化行駛，量測車輛的馬達與煞車。使用三個終端機，順序是：`vehicle`、`record`、`speed-steps`。當你執行 `just waypoint engage` 時，車輛就會起步。

| Recipe | 作用 |
|--------|------|
| `just calibration vehicle VEHICLE_ID [KEY:=VALUE ...]` | 沒有規劃器的車輛堆疊，以 ArUco 板定位 |
| `just calibration record [NAME]` | 把下方報告所需的內容，連同致動器的參數，錄到 `rosbags/calibration_<time>` |
| `just calibration speed-steps [STEPS] [HOLD] [MAX_DISTANCE]` | 啟用後**會駕駛車輛**，依序走過各個目標速度；預設是 0、0.3、0.6、0 m/s，每個 4 s，最多 2.5 m |
| `just calibration fit-motor BAG [-o FILE]` | 以速度階梯的錄製擬合馬達模型 |
| `just calibration braking-report BAG` | 每次停車的反應時間與減速度 |
| `just calibration detector-report BAG LIDAR` | 反光板偵測器的偵測率與耗時（`vlp16` 或 `robin-w`） |

## `control`：控制系統測試

| Recipe | 作用 |
|--------|------|
| `just control basic vehicle_id:=car_b` | 只有車輛介面，使用該車的調校 |
| `just control straight` | 以 0.8 m/s 直行約 10 m，然後停車 |
| `just control circle` | 向左繞約一圈，轉向 15 度，速度 0.6 m/s，然後停車 |

請先啟動 `basic`。這兩條軌跡會直接送到車輛介面：沒有規劃器，也沒有速限會作用於它們。第一次嘗試時請把車輪架空。見[調校與測試](../guides/vehicle-control/tuning-and-testing.md)。

## `coss`：COSS Park 場景

| Recipe | 作用 |
|--------|------|
| `just coss planning-sim` | 在 COSS 地圖上執行 `just sim planning` |
| `just coss logging-sim [cpu\|gpu]` | 由錄製供應資料的堆疊 |
| `just coss play-rosbag [RATE]` | 從第二個終端機，把錄製播放給執行中的 `logging-sim` |
| `just coss download-rosbag` | 取回錄製資料 |
| `just coss demo` | 與 `just demo run` 相同 |

預設的 `logging-sim cpu` 會傳入 `pose_source:=ndt launch_perception:=false`；`gpu` 則傳入 `pose_source:=cuda_ndt` 並執行感知。每個啟動 recipe 都會印出它執行的 `play_launch` 指令。見[路徑規劃模擬](../tutorial/02-planning-simulation.md)與[記錄重播模擬](../tutorial/03-logging-simulation.md)。

## `demo`：端到端執行的場景

這次執行、它的變體與它的報告做了什麼，見[COSS Park 場景](../running/coss-park-scenario.md)。

| Recipe | 作用 |
|--------|------|
| `just demo check` | 檢查 rosbag、地圖、建置、`play_launch` 與 CUDA 工具鏈；若缺少任何東西就以非零值結束 |
| `just demo fetch-data` | 若缺少 rosbag 就下載 |
| `just demo prepare` | `fetch-data`，然後 `just build` |
| `just demo run [LABEL]` | COSS 重播，從頭到尾 |
| `just demo run-headless`、`run-manual-init`、`run-raw-speed` | 它的變體 |
| `just demo stop` | 停止某次執行留下的堆疊 |
| `just demo list-runs`、`clean` | 列出或刪除已錄製的執行 |
| `just demo report`、`yaw-bias`、`map-quality [RUN_DIR]` | 某次執行的報告，預設是最新的 |
| `just demo compare a=DIR b=DIR` | 並排比較多次執行 |
| `just demo bench`、`bench-offline`、`bench-nvtl-probe`、`bench-report` | 匹配器基準測試 |
| `just demo exhibition VEHICLE_ID [MODEL]` | 車上的即時感知，沒有地圖、定位、規劃或控制 |

`exhibition` 會在 RViz 中顯示偵測結果。`MODEL` 預設是 `centerpoint`；`centerpoint_tiny` 需要的 GPU 較少。

## `map`：地圖建立與驗證

依序從建圖行駛到地圖目錄。`BAG` 與 `MAP_DIR` 都是目錄。

| Recipe | 作用 |
|--------|------|
| `just map stack VEHICLE_ID` | 只有車上的感測器，用於以遙控器進行的建圖行駛 |
| `just map record --vehicle-id VEHICLE_ID` | 把行駛錄到 `rosbags/map_<date>_<time>`，並在按下 Ctrl-C 時檢查它 |
| `just map check-bag BAG` | 再次檢查 GLIM 能否使用某份錄製 |
| `just map glim BAG [--cpu] [--keep-dump]` | 以 GLIM 建立點雲，寫到 `BAG_glim/raw_map.pcd` |
| `just map downsample CLOUD MAP_DIR --voxel V` | 把點雲減少為每 `V` 公尺一個點，存為 `MAP_DIR/pointcloud_map.pcd` |
| `just map check-lanelet MAP_DIR` | 檢查 lanelet2 地圖是否為帶有速限的封閉迴圈 |
| `just map lanelet-speed MAP_DIR` | 列出速限；`--all`、`--corners`、`--straights KMH` 或 `--lanelet ID=KMH` 會設定它們 |
| `just map replay VEHICLE_ID MAP_DIR BAG [KEY:=VALUE ...]` | 對地圖重播一份錄製，並給出定位報告 |
| `just map check MAP_DIR [POSE_SOURCE]` | 檢查地圖目錄是否可用，預設針對 `cuda_ndt` |
| `just map grid-from-pcd MAP_DIR [--z-min A --z-max B]` | 由點雲地圖的一段高度帶建立佔據網格 |
| `just map grid-from-bag BAG MAP_DIR` | 由錄製的行駛建立佔據網格 |

- `record --kind run --map MAP_DIR` 改為錄製在地圖上的行駛，包含定位、規劃與控制的主題。
- `check-lanelet` 接受 `--direction cw|ccw` 與 `--start-boundary [MIN,MAX]`，以要求更多條件。
- `check` 也會確認網格與 lanelet2 地圖位於同一個座標系。不帶 z 限制時，`grid-from-pcd` 會印出高度分佈與建議的高度帶。其他旗標：`--resolution`、`--min-points`（PCD）與 `--min-hits`（bag）。

每一步需要什麼、寫出什麼，見[地圖](../guides/maps.md)。

## `sim`：模擬

| Recipe | 作用 |
|--------|------|
| `just sim planning [map_path:=DIR] [KEY:=VALUE ...]` | 路徑規劃模擬器：沒有感測器、定位、GPU 或 rosbag。除非給了 `map_path`，否則使用 COSS Park |
| `just sim rc [KEY:=VALUE ...]` | RC 模擬器：Autoware 的規劃，搭配真實的車輛介面與車輛的模型 |
| `just sim fit-coastdown CSV` | 以滑行資料重新擬合模擬器的滾動阻力與空氣阻力 |
| `just sim coss-park` | 記錄重播模擬、rosbag 與定位錄製，以固定的延遲啟動。需要 GNU `parallel`；建議改用 `just demo run` |

`just sim rc` 的參數：

| 參數 | 預設值 | 意義 |
|---|---|---|
| `map` 或 `track` | 一段直線 | 地圖目錄 |
| `variant` | `nominal` | 車輛模型的變體 |
| `rviz` | 有顯示器時為 `true` | 啟動 RViz |
| `enable_object_recognition` | `false` | `true` 會把在 RViz 中放置的虛擬物件傳給規劃 |

其餘的見 [RC 模擬器](../guides/rc-simulator.md#啟動參數)。

### 已棄用的名稱

它們仍可使用，並會印出新的名稱。

| 已棄用 | 改用 |
|------------|-----|
| `just sim logging` | `just coss logging-sim` |
| `just bag download` | `just coss download-rosbag` |

## `tool`：開發與監控

| Recipe | 作用 |
|--------|------|
| `just tool rviz` | 以 AutoSDV 的版面開啟 RViz |
| `just tool plotjuggler` | 把主題對時間作圖，即時或來自 bag |
| `just tool tui` | 行駛監控器：在終端機顯示狀態、姿態、速度與 NDT 統計 |
| `just tool preflight [--window N]` | 車輛為什麼無法進入自動駕駛或不移動：唯讀的檢查，依修正的順序排列 |
| `just tool controller` | 鍵盤手動控制，在一個視窗中（需要顯示器） |
| `just tool zed` | 只有 ZED 節點 |

**`tui`** 也能從鍵盤操作系統：它以具名的姿態設定初始姿態與路線、啟用自動駕駛、停車並限制速度，所以不用 RViz 也能透過 SSH 使用。這些姿態位於 [`scripts/testing/drive/poses.json`]([[ autosdv_src ]]/scripts/testing/drive/poses.json)，是 COSS Park 的。

**`controller`** 不經規劃器就移動車輛。它的速度與轉向限制位於 [`src/vehicle/control_test/config/keyboard_control.yaml`]([[ autosdv_src ]]/src/vehicle/control_test/config/keyboard_control.yaml)（隨附值為 1 m/s）。

## `twin`：Isaac Sim 數位分身

Isaac Sim 6.1 中的車 A，由 AutoSDV 的 Autoware 駕駛。需要 Isaac Sim（`ISAAC_ROOT`）與一份 scenario-world-bridge 的取出（`SWB_ROOT`）。說明見 AutoSDV 儲存庫中的 [`docs/guides/isaac-twin.md`]([[ autosdv_src ]]/docs/guides/isaac-twin.md)。

| Recipe | 作用 |
|--------|------|
| `just twin world [STEP]` | 建立 COSS 世界，可從指定的步驟開始 |
| `just twin up [ROUTE] [WORLD]` | 在 ROS domain 47 上啟動模擬器與 Autoware |
| `just twin drive [ROUTE]` | 定位、設定目標、啟用自動駕駛並等待抵達 |
| `just twin record [NAME]` | 以 `just bag record-proof` 的主題錄製這次執行 |
| `just twin down` | 停止 `up` 所啟動的東西 |
| `just twin generate`、`check` | 寫出由車輛規格產生的檔案，或檢查它們是否為最新 |
| `just twin vehicle-check` | 在平坦的平面上單獨測試模擬車 |

## `waypoint`：路徑點追蹤

以路徑追蹤器（預設為 pure pursuit）與 ArUco 定位跟隨路線，取代 Autoware 的規劃器。路線是一個含有 `route.yaml`、`path.csv` 與其標記地圖的目錄；以 `route:=NAME` 或 `route_dir:=DIR` 選定。

| Recipe | 作用 |
|--------|------|
| `just waypoint stack VEHICLE_ID [KEY:=VALUE ...]` | 車上的堆疊，預設使用路線 `hall_demo` |
| `just waypoint bench [KEY:=VALUE ...]` | 在工作站上執行同一個堆疊，搭配車輛的模型 |
| `just waypoint preflight` | 啟用之前的檢查 |
| `just waypoint engage`、`disengage` | 開始與停止行駛 |
| `just waypoint restart-run` | 從車輛目前的位置開始新的一次執行 |
| `just waypoint reinit` | 車輛放回起點框後重新定位 |
| `just waypoint health` | 執行中堆疊的頻率、CPU、記憶體、GPU 與溫度 |
| `just waypoint camera-check [ROUTE_DIR] [SECONDS]` | 在起點框中檢查標記定位的品質 |
| `just waypoint loc-check [DIR]` | 手動沿路線行駛並觀察定位 |
| `just waypoint make-uturn RADIUS`、`make-straight LENGTH` | 產生路線；不帶 `--write` 時只是試跑 |
| `just waypoint route-map [DIR]` | 由路線的 `route.yaml` 重新產生它的標記地圖 |
| `just waypoint steer-hold OFFSET`、`steer-fit OFFSET:RADIUS ...` | 量測轉向比例。`steer-hold` **會駕駛車輛**繞圈 |
