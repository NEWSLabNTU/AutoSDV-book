<!--
Translation Metadata:
- Source file: 11-build-the-map.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 11. 點雲與 Lanelet 地圖

建立車子要行駛的地圖：錄製一趟行駛，用 GLIM 把它變成點雲，再在上面畫出一圈車道。車子對著點雲定位，沿著迴路規劃。這是 Autoware 在走廊規模下的工作順序：**先有地圖，再於地圖上定位（[第 12 章](12-localize-on-the-map.md)），然後才是規劃與駕駛（[第 13 章](13-ndt-lap.md)）。**

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../../figures/labs/lab3/mapping-drive.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/labs/lab3/mapping-drive.webm" type="video/webm">
  </video>
  <figcaption>建圖行駛（3 倍速）：以遙控器手動操控車子，用步行速度繞走廊兩圈，同時由筆電錄製。</figcaption>
</figure>

| | |
|---|---|
| **你需要** | 一台裝有 3D LiDAR 與 ZED X Mini 相機（會用到它的 IMU）的 AutoSDV 車輛；一支遙控器；一條能繞圈行駛的走廊或一個房間；一個可執行 [Vector Map Builder](vector-map-builder.md) 的瀏覽器 |
| **不需要車的部分** | 步驟 2 與 3 可在任何一台 AutoSDV 機器上執行：[推薦安裝方式](../getting-started/installation/recommended.md)，再以 `./setup.sh --run --only glim` 安裝 GLIM。有 NVIDIA GPU 時 GLIM 會快得多 |
| **時間** | 在車上用一個時段行駛（約 30 分鐘），之後在桌前幾個小時 |
| **先備內容** | [地圖](../guides/maps.md)、[定位方法](../guides/localization-methods.md)、[記錄重播模擬](../tutorial/03-logging-simulation.md) |

## 指令與資料夾

每個步驟都是一個 `just map` recipe，包裝 `autosdv_map_tools` 中的一個工具。請 **從 AutoSDV 複本的根目錄** 執行它們，並使用 `direnv` 已載入 `.envrc` 的終端機：

```bash
cd ~/AutoSDV          # 你的複本所在位置；進入時 direnv 會載入 .envrc
just --list map
```

!!! warning "使用 direnv，而不是 setup 檔"
    `.envrc` 也會選擇 ROS 2 的中介軟體。如果某個終端機改用手動方式 source `install/setup.bash`，它就看不到從其他終端機啟動的節點。

| 資料夾 | 內容 |
|---|---|
| 複本中的 `rosbags/` | 錄製資料，以及放在每份錄製旁邊的 GLIM 輸出。Git 會忽略它 |
| **地圖資料夾** | 你完成的地圖：`pointcloud_map.pcd`、`lanelet2_map.osm`、`map_projector_info.yaml`。放在哪裡都可以；本教學使用 `$HOME/maps/corridor` |

指令中寫的是 `my_car`：請換成你這台車的實例資料夾（它會選擇該車的感測器與校正）；請見[感測器啟動](08-bring-up-sensors.md)或[在車上執行](../running/on-the-vehicle.md)。

## 步驟 0：迴路與起始標記

選一圈車子能行駛的封閉迴路：環繞中庭的走廊，或把家具移開的房間。在地板上用膠帶貼出 **起始標記**：一個 T 字，它的直桿沿著迴路指向行駛方向，從上方看為順時針。

**GLIM 會把地圖的座標系固定在錄製開始的地方**：原點是最初幾次掃描時 IMU 的位置，z 向上，水平軸則是 LiDAR 當時的軸向。從標記處開始錄製，地圖原點就是這個標記，也是第 13 章每一圈的起點。

<figure markdown>
  ![從上方看的範例地圖](../figures/labs/lab3/example_map_lanelets.webp){ width="560" }
  <figcaption>你要建立的成果：環繞內部中庭的走廊，以這些步驟建圖，並有一圈順時針迴路，由四段直線（藍色）與四個轉角（橘色）組成。紅點是地圖原點，位於起始標記上；它後方 0.5 m 的深色橫線是步驟 3 的起始邊界。</figcaption>
</figure>

## 步驟 1：建圖行駛錄製

1. **檢查兩顆電池。** 把車放在起始標記上：後軸位於 T 字的交叉處上方，車頭沿著直桿的方向。
2. **終端機 1：感測器**（LiDAR、ZED 的 IMU、輪速、座標轉換）。沒有東西會驅動馬達；你用遙控器操控。

    ```bash
    just map stack my_car
    ```

    當 LiDAR 主題讀到約 10 Hz 時，感測器就已就緒：Robin-W 用 `ros2 topic hz /sensing/lidar/iv_points`，VLP-16 則用 `/sensing/lidar/velodyne_points`。

3. **終端機 2：錄製，車子仍停在標記上。** bag 會寫到 `rosbags/map_<date>_<time>`。

    ```bash
    just map record --vehicle-id my_car
    ```

4. **行駛：**

    1. 讓車子在標記上靜止 **10 s**；
    2. 以步行速度（**不超過 0.8 m/s**）繞迴路行駛，並 **至少閉合迴路兩次**；
    3. 停下，並讓車子靜止 **10 s**；
    4. 在終端機 2 按 Ctrl-C 停止錄製。

    靜止的時段讓 GLIM 估計重力與 IMU 的偏差；第二圈則為它提供 *迴路閉合*，用來消除累積的漂移。

5. **離開之前先讀檢查結果。** 錄製停止時會檢查 bag：

    ```text
    PASS  LiDAR topic                         /sensing/lidar/iv_points: 1932 scans
    PASS  LiDAR intensity and per-point time  fields x y z intensity ...
    PASS  IMU >= 100 Hz                       /sensing/camera/zedxm/imu/data: 199 Hz
    PASS  TF links LiDAR and IMU              robin_w <-> zedxm_imu_link, ...
    PASS  duration >= 60 s                    196 s
    PASS  speed <= 0.8 m/s                    max 0.60 m/s
    PASS  still >= 8 s at start and end       start 14 s, end 12 s

    rosbags/map_20261120_101500: usable for mapping
    ```

    每一行都必須是 `PASS`；否則趁現在只需五分鐘時重新行駛。之後若要再檢查 bag：`just map check-bag rosbags/map_20261120_101500`。

6. 在終端機 1 按 Ctrl-C。

<div class="grid" markdown>

![沿著欄杆的建圖行駛](../figures/labs/lab3/mapping-drive-railing.webp)

![在轉角處的建圖行駛](../figures/labs/lab3/mapping-drive-corner.webp)

</div>

## 步驟 2：以 GLIM 建立點雲地圖

### 2.1 GLIM 建圖

```bash
just map glim rosbags/map_20261120_101500
```

GLIM 會播放 bag、最佳化地圖，然後結束，並從 bag 讀取 LiDAR 的型號與 IMU 相對於它的姿態。結果會放在 bag 旁邊：

| `rosbags/map_20261120_101500_glim/` 中的檔案 | 內容 |
|---|---|
| `raw_map.pcd` | 完整的地圖，含有強度 |
| `glim_report.yaml` | 輸入、耗時、點數與地圖大小 |
| `glim_run.log` | GLIM 自己的輸出，供失敗時查看 |

它在桌機 GPU 上比實際時間稍快，在車上較慢；在 bag 後面加上 `--cpu` 可不使用 CUDA 執行。在它的輸出中檢查兩件事：

- **`T_lidar_imu` 那一行說明其來源是 bag。** 出現 `WARNING: T_lidar_imu is identity` 表示 bag 中缺少 LiDAR 與 IMU 之間的轉換，這張地圖不可信。
- **大小與你行駛的場地相符**：最後幾行會給出點數與以公尺為單位的範圍。

??? tip "在 GLIM 的檢視器中查看地圖"
    執行這個 recipe 時加上 `--keep-dump`，然後在有圖形介面的桌面上開啟 dump，並對 *Do optimization?* 回答 **No**；地圖已經最佳化過了：

    ```bash
    just map glim rosbags/map_20261120_101500 --keep-dump
    ros2 run glim_ros offline_viewer --map_path rosbags/map_20261120_101500_glim/glim_dump
    ```

    ![GLIM 檢視器中的走廊地圖](../figures/labs/lab3/glim_export_1_menu.webp)

    *File*、*Save*、*Export Points* 會寫出一個 `.ply` 檔，下一個步驟也接受這種檔案。如果在 VNC 桌面上視窗一直是黑的，請在指令前面加上 `vglrun -d egl`。

### 2.2 降採樣

每個 0.1 m 體素只保留一個點，並把結果寫到地圖資料夾：

```bash
just map downsample rosbags/map_20261120_101500_glim/raw_map.pcd $HOME/maps/corridor --voxel 0.1
```

它會建立資料夾並寫出：

- `pointcloud_map.pcd`，採用 Autoware 地圖載入器所讀取的二進位格式；
- `map_projector_info.yaml`，內容是 `projector_type: Local`：lanelet 的座標就是點雲自己的 x 與 y，沒有經緯度，正是室內所需要的。

它會印出檔案大小，超過 50 MB 時會失敗；範例走廊的 160 萬個點降採樣後不到 1 MB。較大的體素載入較快，但會把 NDT 用來匹配的細節平均掉。

## 步驟 3：Lanelet 迴路

這個迴路是一張 **lanelet2 地圖**：由 *lanelet*（介於左右邊界之間的車道區段）串成的鏈，每一個都是前一個的後繼，Autoware 的規劃器沿著它安排路線。請在 TIER IV 以瀏覽器執行的 **Vector Map Builder** 中畫出它；[Vector Map Builder 頁面](vector-map-builder.md)說明每一項操作。

1. 載入 `$HOME/maps/corridor/pointcloud_map.pcd`，並以 **Local 投影器** 建立 lanelet 地圖。
2. **畫出一圈封閉的順時針迴路**：先畫直線，再用 *Add Joint Lanelet* 畫每個轉角。
3. 把穿過原點的直線切開，**在起始標記後方 0.4-0.6 m 處放一條 lanelet 邊界**（以 0.5 m 為目標）。
4. **為每個 lanelet 設定速限**，最高 10 km/h。
5. **匯出** 地圖，並存成 `$HOME/maps/corridor/lanelet2_map.osm`。

### 迴路設計

Autoware 會把 lanelet 附近的每一面牆、欄杆與柱子都當作障礙物。有四個性質決定車子能不能行駛你的迴路：

![畫轉角的四種方式](../figures/labs/lab3/loop-design.webp)

- **沿著走廊的中間走。** 靠近中心線的牆會落在規劃器的裕度之內，車子便拒絕移動。
- **讓車道寬度符合走廊的可用寬度**，兩側各扣除一點與牆的間距。窄車道會讓車子幾乎沒有餘裕，稍微偏離就被視為離開車道。
- **把轉角畫得寬鬆圓滑。** 每段直線在轉角前 1.5-2 m 結束，讓連接用的 lanelet 形成寬大的弧線；太急的轉角，車子轉不過去。
- **讓迴路避開固定物體**：柱子、門，以及邊緣的家具。

!!! info "為什麼需要起始邊界"
    第 13 章用 **一個目標** 就行駛一整圈，目標在起點 *後方* 約 1.0 m 處。Autoware 無法安排路線到達位於車子後方、又在車子自己 lanelet 之內的目標（它會規劃往後退的那幾十公分，而且永遠不會出發），所以目標必須落在前一個 lanelet 中。在起點後方 0.4-0.6 m 處的邊界會讓目標落在那裡。

### 迴路檢查

```bash
just map check-lanelet $HOME/maps/corridor --direction cw --start-boundary
```

```text
  requirement     result  measured                    reason
  loop            PASS    9 lanelets, 97.8 m
  direction       PASS    cw, signed area -645.4 m^2
  speed limits    PASS    10-10 km/h
  start boundary  PASS    0.50 m behind the origin
  hint: the map origin (the start mark) projects onto lanelet 246, 0.50 m past ...
  hint: the loop leaves the start mark towards the map's +x (heading -3 deg): ...
  hint: good, the start lanelet begins 0.4-0.6 m behind the start mark
  hint: a goal 1 m behind the start falls in lanelet 176, the previous one: good

PASS
```

| 要求 | 通過條件 |
|---|---|
| **loop** | 各 lanelet 依後繼關係形成一條封閉的鏈 |
| **direction** | 迴路的轉向與 `--direction` 指定的相同。不加這個選項時，兩種方向都會通過；逆時針迴路請用 `--direction ccw` |
| **speed limits** | 每個 lanelet 的速限都大於 0 且不超過 10 km/h |
| **start boundary** | 有一條邊界位於原點後方 0.4-0.6 m，且原點與迴路的距離在 1 m 以內。只有加上 `--start-boundary` 才會檢查 |

注意 **起始方向** 的 hint：迴路離開起始標記時所沿的地圖軸。GLIM 會把地圖對齊 LiDAR，所以車子起始時可能朝向 +x 或 -x；從現在起，每次 *2D Pose Estimate* 都要朝那個方向拖曳。

這項檢查只讀取地圖檔；[第 13 章](13-ndt-lap.md#模擬器預演)會在模擬中行駛這個迴路。

### 速限變更

```bash
just map lanelet-speed $HOME/maps/corridor                            # 列出速限
just map lanelet-speed $HOME/maps/corridor --corners 4 --straights 8  # 設定速限，km/h
```

Autoware 在啟動時讀取地圖，所以變更之後請重新啟動堆疊。

## 成果

```
$HOME/maps/corridor/
    pointcloud_map.pcd          GLIM's map, 0.1 m voxels
    lanelet2_map.osm            the clockwise loop, Local projector
    map_projector_info.yaml     projector_type: Local
    map_tools.yaml              a record of how the map was made
```

請保留這個資料夾與建圖 bag 的備份，下一章會重播這份 bag 來量測定位：[第 12 章](12-localize-on-the-map.md)。

## 疑難排解

| 症狀 | 可能原因或處理方式 |
|---|---|
| *No such file*、找不到套件，或節點在執行但每個主題都是空的 | 終端機不在複本的根目錄、`.envrc` 尚未允許（`direnv allow`），或複本尚未建置 |
| bag 檢查的 *still … at start and end* 未通過 | 車子在靜止時段移動了，或最後一次靜止之後隔太久才按 Ctrl-C |
| bag 檢查的 *speed* 未通過 | 行駛中有某處超過 0.8 m/s；請開慢一點 |
| `just map glim`：*GLIM exited without a dump* | 閱讀它印出的紀錄結尾。若是 CUDA 失敗，請加上 `--cpu`；若是 DDS 無法啟動，請執行 `./setup.sh --run --only cyclonedds-sysctl` |
| GLIM 的地圖重影、彎曲或模糊拖曳 | 行駛缺少靜止時段或迴路閉合，或開得太快 |
| `just map downsample`：*over the limit* | 使用較大的 `--voxel` |
| 檢查的 *direction* 未通過 | lanelet 的方向相反：把每一個都反轉，或傳入你想要的方向 |
| 檢查的 *loop* 未通過 | 有 lanelet 沒有後繼：缺了一個轉角，或有兩個 lanelet 的終點與起點沒有相接 |
| 檢查的 *start boundary* 未通過 | 在原點後方 0.5 m 處切開穿過起始標記的直線；如果顯示原點 *off the loop*，表示迴路沒有經過起始標記，或錄製不是從標記開始的 |
| 迴路檢查找不到地圖 | 瀏覽器把它存成了 `lanelet2_maps.osm`；請改名為 `lanelet2_map.osm` |
| 工作站上沒有任何節點啟動；DDS 緩衝區錯誤 | 工作空間的 CycloneDDS 設定檔要求 10 MB 的 socket 緩衝區：`sudo sysctl -w net.core.rmem_max=10485760` |
