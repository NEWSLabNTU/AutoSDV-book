<!--
Translation Metadata:
- Source file: 16-aruco-waypoint-pursuit.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 16. ArUco 定位與路徑點追蹤

在大廳四周放置印好的 ArUco 標記板，用一次行駛把它們測繪成地圖，然後讓車子只靠這些標記板定位，自行駛完一條用膠帶貼出的迴轉路線。本章離開 Autoware 的規劃，改用 AutoSDV 自己的路徑點追蹤器（[`src/planning/autosdv_waypoint_follower`]([[ autosdv_src ]]/src/planning/autosdv_waypoint_follower)）：以純追蹤（pure pursuit）跟隨一串路徑點，並以相機標記取代 LiDAR 地圖。它不需要點雲地圖，也不需要 lanelet，所以在任何大廳都能很快架設起來。

<figure style="text-align: center; margin: 1.5em auto; max-width: 960px;">
  <video autoplay loop muted playsinline controls poster="../../../figures/labs/lab2/uturn-phone.poster.webp" style="width: 100%; border-radius: 8px;">
    <source src="../../../figures/labs/lab2/uturn-phone.webm" type="video/webm">
  </video>
  <figcaption>以 0.8 m/s 自動駕駛完成迴轉（實際速度）。車子只以六塊測繪過的標記板定位：沒有 LiDAR，也沒有房間的地圖。</figcaption>
</figure>

| | |
|---|---|
| **你將會** | 列印並測繪 ArUco 標記板、手動檢查定位、產生一條迴轉路線、在工作站上預演、用路徑點追蹤器駕駛它，並解讀該次執行 |
| **你需要** | 一台裝有 ZED X Mini 相機的 AutoSDV 車輛；四到六塊印好的標記板；約有 8 × 6 m 淨空地面的大廳；地板膠帶；一支遙控器與一個拿著它的人 |
| **時間** | 半個時段用於放置與測繪標記板；之後則是電池允許多少次執行就做多少次 |
| **先備內容** | [教學 9](09-drive-the-vehicle.md)、[定位方法](../guides/localization-methods.md)、[在車上執行](../running/on-the-vehicle.md) |

## ArUco 定位管線

沒有點雲地圖，沒有 LiDAR。車上的相機看見一塊標記板，Autoware 的 `ar_tag_based_localizer` 把該標記板在地圖中的已知姿態換算成車子的姿態，EKF 再把這些定位結果與輪速和陀螺儀融合。兩次看見標記板之間，EKF 只靠里程計維持姿態。

![ArUco 流程：ZED 影像與標記地圖供應 ar_tag_based_localizer，ZED IMU 與霍爾感測器供應 gyro_odometer，兩者在 EKF 中融合成 /localization/kinematic_state，再與 path.csv 一起驅動路徑追蹤器與車輛介面](../figures/diagrams/aruco-flow.webp)

有兩個後果決定了整章的做法：

- **定位器會拒絕離 EKF 姿態超過 1.0 m 的定位結果**，所以 EKF 的起點必須接近真實位置。`start_pose_init` 會以路線的起點框為它設定初始值：永遠讓車子從框內出發，並朝著路線方向。
- **失去定位時車子會自行停下。** `localization_monitor` 節點會在 5 s 沒有被接受的標記板定位，或車子偏離路徑超過 0.8 m 時，讓 Autoware 發起[最小風險操作](../guides/mrm.md)，車子隨即煞車。請把標記板放在不會發生這種情況的位置。

## 步驟 0：標記板列印

定位器讀取的是 `DICT_5X5_1000` 系列。每塊標記板都盡可能印大（我們的是 600 mm 的板子），黑色方塊周圍留白邊，並裝成堅硬而平整；彎曲的板子就是彎曲的量測。

```python
# pip install "opencv-contrib-python>=4.7"
import cv2
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
for i in (10, 11, 14, 15, 16, 19):                  # 任意 ID，每個只用一次
    img = cv2.aruco.generateImageMarker(d, i, 1400) # 黑色方塊，1400 px
    img = cv2.copyMakeBorder(img, 200, 200, 200, 200, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(f"aruco_{i}.png", img)
```

列印後用尺 **量測黑色方塊**：從黑色的一邊到另一邊，而不是整塊板子。這個數字 `marker_size` 會縮放地圖中的每個距離：實際印成 0.48 m 卻宣告為 0.4667 m 的板子，會讓每塊標記板都遠了 3 %。預設值是我們標記板的 0.48 m（`autosdv_aruco_localization/config/boards.yaml`）；請在測繪時用 `marker_size:=` 給出你自己的值。

## 步驟 1：路線與標記板擺放

一條路線是一個資料夾：`route.yaml`（速度、圈數、起點框、標記板）、`path.csv`（路徑點），以及由它們產生的標記地圖。你從尺寸來產生它：

```bash
cd ~/AutoSDV
just waypoint make-uturn 1.1            # 試跑：印出路線與標記板表
just waypoint make-uturn 1.1 --write    # 寫入 routes/uturn
```

這條路線是 2 m 直線、半徑 1.1 m 的向右迴轉，再 2 m 直線返回：總長 7.45 m，兩段直線的中心相距 2.2 m，速度 0.8 m/s。這個指令也會搜尋標記板的配置，並印出每塊板子該放的位置，從起點框開始量；對這條路線，它找到的是四塊板子的配置。表中的 ID 只是佔位用，因為測繪會讀取真實的 ID。用膠帶貼出車子的起點框，以及與它齊平的停止線。

![從上方看的迴轉路線](../figures/labs/lab2/uturn-route.webp)

*從上方看的路線，搭配手動擺放的六塊標記板，每塊都畫成它面對的方向。它適合比產生的四板配置更小的場地（約 6 × 4 m）。*

<div class="grid" markdown>

![從起點框看場地](../figures/labs/lab2/field-overview.webp)

![從遠端看場地](../figures/labs/lab2/field-overview-far.webp)

</div>

<div class="grid" markdown style="grid-template-columns: repeat(3, 1fr);">

![起點框](../figures/labs/lab2/field-start-box.webp)

![停止線](../figures/labs/lab2/field-stop-line.webp)

![從起點框看到的標記板](../figures/labs/lab2/field-car-view.webp)

</div>

*一個場地範例：貼出的路線、起點框與停止線，以及從車子起始位置看到的標記板。*

使用印出的表格，或憑目視擺放標記板，讓車子 **從起點框至少看見兩塊、在停止線看見一塊、整個迴轉過程中都看見一塊**。標記板要完整出現在影像中、距離最多約 5 m，而且不能太斜，才算看見。把它們立在地板上面向路線，略微後傾，不要平貼在遠處的牆上。

其他尺寸，以及迴轉路線旁的一條直線測試路線：

```bash
just waypoint make-uturn 1.5 --leg 3 --write   # 半徑 1.5 m、直線 3 m；取代 routes/uturn
just waypoint make-straight 3 --write          # routes/straight_3m，使用相同的起點框與標記板
```

隨附的路線有一條 `hall_demo`，是給較大場地的 10 × 4 m 橢圓。它的標記板位置是虛構的：使用之前請先測繪你自己的。

### 無車預演

車輛測試台在工作站上執行同一套堆疊，以模型代替車子的馬達、輪速感測器與相機。沒有任何東西會驅動馬達：

```bash
just waypoint bench route_dir:=$PWD/routes/uturn    # 終端機 1
just waypoint preflight                             # 終端機 2：準備好了嗎？
just waypoint engage                                # 模擬車駛完路線
```

在終端機 1 加上 `camera:=mock`，標記板就會被畫進相機影像，並由真實的定位器讀取。

## 步驟 2：標記板測繪

緩慢駛過每一塊標記板一次，就能建立地圖。指名要當作原點的標記板，並給出你的車的實例：

```bash
just aruco-map survey 19 vehicle_id:=car_c --align
```

1. **掃描。** 推動或緩慢駕駛車子（約 0.3 m/s）經過每塊標記板，每塊都從兩三個位置觀看，並轉向成群的標記板，讓好幾塊出現在同一張影像中。可以的話，在起點結束。紀錄會列出每塊新的標記板。按 Ctrl-C：測繪程式會對所有關鍵影格與標記板求解光束法平差（bundle adjustment）。
2. **對齊**（`--align`）。測繪結果位於原點標記板的座標系中；貼出的路線則有自己的座標系，起點框在原點，第一段沿著 +x。把車放進起點框，朝著第一段的方向；出現 `READY` 時，沿第一段直行 2 m 以上，停下，按 Ctrl-C。這段行駛所擬合出的直線就成為 +x。

結果是一個目錄 `surveys/<date>_<time>/`，而 `surveys/latest` 會指向它：

| 檔案 | 內容 |
|---|---|
| `route.yaml` | 標記板（`x, y, z, yaw, pitch, roll`）、`marker_size`、`dictionary`、`start_pose` |
| `lanelet2_map.osm` | 每塊標記板一個 lanelet2 `pose_marker` 多邊形，也就是定位器讀取的內容 |
| `survey_report.yaml` | 每塊標記板的觀看次數、重投影誤差、1σ 位置與航向；會標出觀看少於 3 次、不確定度超過 5 cm 或 1°，或傾斜超過 10° 的標記板 |
| `align_report.txt` | 對齊行駛有多直，以及這對航向的意義 |
| `survey_data.npz` | 錄製資料：`just aruco-map solve DIR` 不需要車子就能重新求解 |

繼續之前請閱讀 `survey_report.yaml`：被標出的標記板值得再經過一次。用錯 `marker_size` 做的測繪，不需要車子就能修正：`just aruco-map solve DIR marker_size:=0.48`。測繪座標系的完整說明在 AutoSDV 的 [`docs/guides/aruco-map.md`]([[ autosdv_src ]]/docs/guides/aruco-map.md)。

### 測繪結果與路線合併

對齊過的測繪結果知道標記板真正的位置；`routes/uturn` 知道路徑。把兩者合併成車子要駕駛的資料夾：

```bash
python3 -c "from autosdv_marker_survey.align import write_route_map; \
    write_route_map('surveys/latest', 'routes/uturn', 'routes/uturn_surveyed')"
```

它會拒絕沒有對齊過的測繪結果。每次重新測繪之後都要再執行一次。任何從同一個起點框貼出的路線，都能與同一份測繪結果合併。

!!! note "已測試的範圍"
    測繪與對齊上次在車上執行時，用的是這些指令的較早版本。這裡所寫的指令是以錄製資料和測試台測試過的，所以不要跳過步驟 3。

## 步驟 3：手動定位檢查

在任何東西自行駕駛之前，先手動駕駛，看看定位器把車子放在哪裡。這套堆疊中沒有任何東西能移動車子；致動器以試跑模式執行：

```bash
just waypoint loc-check routes/uturn_surveyed vehicle_id:=car_c
```

（`just aruco-map check vehicle_id:=car_c` 是對 `surveys/latest` 做同樣的檢查，也就是沒有路線的地圖。）

從車子在起點框內開始，然後推動它，或用遙控器駕駛它，沿著路線走，也稍微偏離路線。

![RViz 中的 loc_check](../figures/labs/lab2/loc-check-rviz.webp)

*使用 `loc_check` 版面的 RViz：相機的偵測結果（左）、測繪過的標記板與其 ID、白色的路線、紅色的定位軌跡，以及標記板定位結果。*

它每 10 s 記錄一次摘要，結束時再附加一份到路線資料夾的 `loc_check_summary.txt`：定位頻率、最長的無定位區間、每次定位離 EKF 里程計多遠，以及與路線的距離。請找出空檔：軌跡靠里程計維持超過兩三秒的地方，就是該再放一塊標記板的位置。

## 步驟 4：速度控制器檢查

這條路線要求車子在急迴轉中維持 0.8 m/s，只有調校過的速度控制器才能做到而不前衝或停住。請先對這台車完成[教學 9](09-drive-the-vehicle.md)：它會量測 ESC 的死區，並在該車自己的 `individual_params/config/<car>/autosdv_vehicle/speed_controller.param.yaml` 中調校預設的 `AckermannSpeedPID`。本章行駛時用的就是這個檔案。

路徑點的啟動檔交給控制器的時間步長，與步階測試不同（`speed_controller_dt_source`，這裡是 `loop`，那裡是 `velocity_report`），這會讓同樣的 `ki_speed` 作用較弱。如果在第 9 章表現良好的調校，在這裡很慢才到達 0.8 m/s，請在步驟 5 的啟動指令加上 `speed_controller_dt_source:=velocity_report`。

如果步驟 6 的速度曲線顯示，迴轉之後轉向負載釋放時出現前衝，請依第 9 章的說明，在該檔案中降低 `ki_speed` 或 `integral_limit`。

## 步驟 5：路線執行

!!! danger "安全"
    - **每次執行都要有人拿著遙控器**，並能隨時切換為手動來接手。只有在他們同意時才切到自動駕駛。
    - 車子處於自動駕駛時，**路線上不可以站人**。絕對不要伸手去抓移動中的車子。
    - **每次執行前都要檢查兩顆電池**：LiPo 每芯降到 3.9 V 就更換：電腦的 6 芯電池組是 23.4 V，馬達的 3 芯是 11.7 V。電力不足的電池組會削弱馬達，並讓速度量測漂移。

把車放進起點框，朝著路線方向。對車子開兩個 SSH 工作階段，各自在 `tmux` 中執行，這樣連線中斷時它們才不會結束。

**終端機 1：堆疊。** 如果車上接有顯示器，`live_view:=true` 會開啟帶有路線、軌跡與標記板定位結果的 RViz，而 `rviz:=false` 則讓 Autoware 自己的 RViz 保持關閉：

```bash
cd ~/AutoSDV
just waypoint stack car_c route_dir:=$PWD/routes/uturn_surveyed rviz:=false live_view:=true
```

**終端機 2：檢查、錄製、出發。**

1. 在車子靜止時，先檢查起點框內的定位，再檢查整套堆疊：

    ```bash
    just waypoint camera-check routes/uturn_surveyed    # 20 s：定位頻率、離散程度、每塊標記板與測繪結果的比較
    just waypoint preflight                             # 節點、頻率、定位、起點框、TF、MRM、模式
    ```

    只要 preflight 印出 `FAIL` 就不要繼續；它會指出是哪一項檢查。

2. 在第三個終端機啟動錄製程式。它會詢問執行中的堆疊正在駕駛哪條路線，並寫入 `rosbags/waypoint_uturn_1`：

    ```bash
    ros2 run autosdv_waypoint_follower record_waypoint_run --car C --name uturn_1
    ```

3. 等拿遙控器的人同意時：

    ```bash
    just waypoint engage
    ```

    車子會駛完路線，並自行停在停止線。

4. 離開自動駕駛模式，然後用 Ctrl-C 停止錄製程式，再停止堆疊：

    ```bash
    just waypoint disengage
    ```

若要不重新啟動堆疊就再跑一次，把車放回框內，執行 `just waypoint reinit`（姿態）與 `just waypoint restart-run`（路線），然後再執行一次 preflight。

在自動駕駛期間，堆疊會在以下情況煞停車子：

| 條件 | 門檻 |
|---|---|
| 沒有被接受的標記板定位 | 5 s |
| 偏離路徑 | 0.8 m |
| 沒有回報路線進度 | 1 s |
| 任何其他最小風險操作 | 堆疊所需的某個節點或主題失效 |

沒有任何檢查會發現處於自動駕駛、卻被擋住或緩慢爬行的車子。拿遙控器的人就是那道檢查。

## 步驟 6：執行結果分析

在車子的桌面，或另一台裝有 AutoSDV 的電腦上，用 PlotJuggler 開啟 bag：

```bash
just tool plotjuggler
```

| 曲線 | 主題 |
|---|---|
| 目標速度 | `/control/command/control_cmd/longitudinal/velocity` |
| 量測速度 | `/vehicle/status/velocity_status/longitudinal_velocity` |
| 馬達 PWM（`data[1]` 是轉向） | `/autosdv/actuator_node/debug/pwm_values/data[0]` |
| 與路徑的距離 | `/planning/waypoint_path_publisher/progress/distance_to_path` |
| EKF 的姿態 | `/localization/kinematic_state` |
| 標記板定位結果 | `/localization/pose_estimator/pose_with_covariance` |

若要看路徑，點一下 `x` 欄位，再按住 Ctrl 點 `y` 欄位，然後用滑鼠 **右鍵** 拖曳這一對，就會得到 XY 圖；*1:1* 會讓兩軸保持相同比例。

依這個順序閱讀曲線：

1. **與路徑的距離。** 在迴轉中或迴轉後出現高峰是正常的。直線上若有穩定的偏移，問題在轉向中心或測繪結果。
2. **標記板定位結果與 EKF 姿態的比較。** 新的標記板進入視野時若出現跳動，表示那塊或前一塊的測繪有誤。
3. **量測速度與目標速度的比較。** 反覆出現的尖峰與低谷是 ESC 的死區（[教學 9](09-drive-the-vehicle.md)）。

!!! tip "bag 是一個目錄"
    如果只給 PlotJuggler `.db3` 檔案，它會回答「No plugin can handle that」；請改開旁邊的 `metadata.yaml`。如果在遠端桌面上曲線一直是黑的，請用 `ros2 run plotjuggler plotjuggler --disable_opengl` 啟動它。

## 其他路徑追蹤器

追蹤器是一個外掛。預設是 `autosdv_waypoint_follower.pure_pursuit:PurePursuit`，它的前視距離與過彎設定在該套件的 `config/path_tracker.param.yaml`。你自己的類別可以在命令列上取代它，請先在測試台上試：

```bash
just waypoint bench route_dir:=$PWD/routes/uturn tracker_class:=my_pkg.my_tracker:MyTracker
```

套件中的 `tracker_api.py` 說明了它預期的類別。

## 遠端連線

車子在場地上沒有螢幕。它的電腦會開啟一個 Wi-Fi 熱點：

1. 先接一次螢幕，在 *Settings → Wi-Fi* 中記下熱點的名稱與密碼，以及車子的位址，通常是 `10.42.0.1`。
2. 用筆電加入該熱點，並執行 `ssh <user>@10.42.0.1`。筆電連在熱點上時沒有網際網路；檔案用 `scp` 傳輸：

    ```bash
    scp -r <user>@10.42.0.1:~/AutoSDV/rosbags/waypoint_uturn_1 .
    ```

3. 若要觀看 RViz 與曲線，用 **RDP**（遠端桌面連線、Remmina）以相同位址檢視車子的桌面。如果 RDP 無法保持連線，請改用 **VNC**，它會啟動第二個桌面：

    ```bash
    ./setup.sh --run --only turbovnc-virtualgl turbovnc-xstartup   # 每台車一次
    /opt/TurboVNC/bin/vncpasswd                                    # 一次
    vncserver :2              # 位於 10.42.0.1:5902 的桌面；用 vncserver -kill :2 停止
    ```

    在那裡用 `vglrun -d :1 rviz2` 啟動 RViz。

## 疑難排解

| 症狀 | 原因或處理方式 |
|---|---|
| 測繪程式拒絕執行：標記板少於兩塊，或從未看見原點 | 開近一點、慢一點；檢查原點 ID 與 `dictionary` |
| `survey_report.yaml` 標出某塊標記板 | 從不同角度再經過它一次；檢查它是否平整、傾斜是否未超過 10° |
| 地圖中的每個距離都略有誤差 | `marker_size` 不是量測到的黑色方塊尺寸：`just aruco-map solve DIR marker_size:=X` |
| preflight 的 *fixes* 未通過 | 從起點框看不到標記板：車子不在框內，或沒有朝著路線方向 |
| preflight 的 *start* 未通過 | 車子不在框內，或放回去之後需要執行 `just waypoint reinit` |
| 堆疊拒絕路線資料夾，或車子行駛時與標記板的真實位置不符 | 路線沒有與測繪結果合併（步驟 2） |
| 車子在途中緊急停車 | 5 s 沒有標記板，或偏離路徑超過 0.8 m：在軌跡靠里程計維持的地方加一塊標記板，並重新測繪 |
| 切到自動駕駛後車子不動 | 電池已到更換門檻；遙控器處於手動；控制器已發生三次錯誤 |
| 車子在低速時前衝、滑行、再前衝 | ESC 的死區：`esc_deadzone_compensation: true` 與量測過的 `drive_floor_pwm` |
| 編輯參數沒有效果 | 堆疊沒有重新啟動，或你編輯的副本不是車子執行的那一份 |
| 車子在迴轉時甩得太開或切得太內側 | 是轉向校正或追蹤器的前視距離，不是速度控制器 |
| 執行期間 `ssh` 連線中斷 | 用遙控器切換為手動，重新登入，執行 `tmux attach` |
| `ssh` 連不到車子 | 筆電沒有連上車子的熱點，或同時連著第二個網路 |
| RViz 視窗是黑的 | 關閉它；它會重新開啟 |

## 成果

一份只靠駛過印好的標記板一次就建成的大廳地圖、一台能以它定位的車，以及一次附有 bag 的自動駕駛執行。同一份測繪結果適用於任何從同一個起點框貼出的路線。若場地更大，或沒有標記板，[教學 11](11-build-the-map.md) 會改為建立 LiDAR 地圖。
