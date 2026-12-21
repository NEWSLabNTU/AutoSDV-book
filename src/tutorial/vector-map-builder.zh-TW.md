<!--
Translation Metadata:
- Source file: vector-map-builder.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# Vector Map Builder 參考

[Vector Map Builder](https://tools.tier4.jp/vector_map_builder_ll2/) 是 TIER IV 以瀏覽器執行的 lanelet2 地圖編輯器。它在瀏覽器中執行（不需安裝），並要求你以免費的 TIER IV 帳號登入。本頁以範例走廊地圖，說明[第 11 章](11-build-the-map.md)在點雲地圖上畫出封閉迴路所需的操作。

## 視窗配置

![載入點雲後的 Vector Map Builder](../figures/labs/lab3/window_overview.webp)

| | |
|---|---|
| 選單 | **File** 用來匯入與匯出，**Create** 用來建立新的 lanelet 地圖 |
| 工具分頁 | 這裡用到的每個繪圖工具都在 **Lanelet2Maps** 上，以開關呈現，工具使用中時會保持開啟 |
| 檢視 | **2D**（從上方看；請在此繪圖）或 **3D**；旋轉開啟/關閉 |
| **Action** | 選取物件可用的按鈕：*Reverse Direction*、*Change Lanelet Width*、*Add Joint Lanelet*、*Measure distance* |
| **Project** | 已載入的 lanelet 地圖（點、線串與 lanelet 的數量）與點雲；眼睛圖示可隱藏或顯示各項 |
| **Problem** | 編輯器在地圖中偵測到的問題 |
| **Edit** | 選取物件的屬性，速限也在其中 |
| 狀態列 | 游標處的 x 與 y，以公尺為單位；使用 Local 投影器時，就是你地圖自己的座標 |

![滑鼠提示](../figures/labs/lab3/mouse_hints.webp){ width="420" }

左鍵用來選取（在 3D 中，拖曳會環繞旋轉）；按住右鍵拖曳會移動視角；滾輪用來縮放；**Shift + 左鍵** 會加入選取；**Esc** 會離開使用中的工具。

## 點雲匯入

1. **File → Import PCD**、**Select PCD files**，從你的地圖資料夾選取 `pointcloud_map.pcd`，保留 *Focus camera to imported file*，再按 **Import**。不需要中繼資料檔。
2. 點雲會以從上方看的方式出現，*Project* 則列出 **1 PointClouds**。把游標移到起始標記上：在你自己的地圖上，讀數會接近 x = 0、y = 0。

<div class="grid" markdown>

![File 選單](../figures/labs/lab3/file_menu.webp)

![Import PCD](../figures/labs/lab3/import_pcd_dialog.webp)

</div>

點雲太暗時：在 *PointCloud* 分頁調低最大強度。牆壁太細時：在 *Settings → Basic* 中提高點數預算。

## 使用 Local 投影器的 Lanelet 地圖

1. **Create → Create Lanelet2Maps。**
2. *Map Projector Info* 底下的欄位必須顯示 **ProjectorType: Local**；如果不是，請選 *Change Map Projector Info* → *Local*。不需要經緯度。
3. **Create。**

![以 Local 投影器執行 Create Lanelet2Maps](../figures/labs/lab3/create_lanelet2maps_local.webp){ width="520" }

!!! warning "投影器必須是 Local"
    `map_projector_info.yaml` 寫的是 `projector_type: Local`。以其他投影器建立的 lanelet 地圖儲存的是經緯度，Autoware 便無法把它放到你的點雲上。

## 直線 Lanelet

一個 lanelet 有左右兩條邊界（兩條線串）與一個方向，由起點到終點。請沿著迴路的每一邊各畫一個直線 lanelet；轉角先留空。

1. 在 **Lanelet2Maps** 上開啟 **Lanelet**。
2. 在車子要走的線上，依照行駛方向，先點直線的起點，再點終點。*Project* 會列出 *Lanelets (1)*。按 **Esc** 離開工具。
3. **每段直線在轉角前 1.5-2 m 結束**（轉角是指兩條中心線相交的位置）：轉角的 lanelet 會填補這個空隙，而空隙的大小決定它的半徑。
4. 對每一邊重複進行，從上方看都要是順時針。

![沿著走廊畫出的第一段直線](../figures/labs/lab3/lanelet_tool_first_lanelet.webp)

在有 lanelet 接在後面之前，*Edit* 面板會顯示 **Next Lanelet is not set**。拖曳點上的箭頭可以移動它。

## 寬度、方向與切割

**寬度。** 選取 lanelet，按 *Change Lanelet Width*，設為該處走廊的可用寬度，兩側各扣除一點與牆的間距；用 *Measure distance*（見下方）量測。

**方向。** *Project* 中地圖的齒輪選單 → **Lanelet direction**，會沿著每個 lanelet 畫出箭頭。方向錯誤的，用 *Reverse Direction* 修正。

<div class="grid" markdown>

![含有 Lanelet direction 的齒輪選單](../figures/labs/lab3/lanelet_direction_menu_deck.webp)

![Reverse Direction 之前](../figures/labs/lab3/direction_before_deck.webp)

![Reverse Direction 之後](../figures/labs/lab3/direction_after_deck.webp)

</div>

**在起始標記處切割。** 開啟 **SplitLanelet**，在 **原點後方 0.5 m** 處（以 *Measure distance* 量測）點選穿過起始標記的直線。後半段會成為前半段的後繼；這就是讓一個目標能行駛一整圈的起始邊界。

## 轉角：Add Joint Lanelet

1. 選取通往轉角的直線，再 **Shift + 點選** 離開轉角的那一段。
2. 按 *Action* 中的 **Add Joint Lanelet**。在順時針迴路中，每個轉角都是 **右** 轉。*Change Point Interval* 保持為 1。
3. **Add。** 一個彎曲的 lanelet 會把兩段連成一條鏈。

<div class="grid" markdown>

![選取兩段直線與 Add Joint Lanelet 對話框](../figures/labs/lab3/add_joint_lanelet_dialog.webp)

![轉角 lanelet](../figures/labs/lab3/joint_lanelet_result.webp)

</div>

用最後一段直線與第一段之間的轉角來閉合迴路。然後逐一選取每個 lanelet，檢查 *Edit* 不再顯示 *Next Lanelet is not set*。若要重做某個轉角，請刪除它（*Edit* 中的垃圾桶圖示）、調整直線，再加入一次。

## 速限、驗證與匯出

- **速限**：對每個 lanelet（包括轉角），在 *Edit* 的 **speed limit** 中輸入 km/h 值，最高 10。轉角的速限可以比直線低。匯出之後可以用 `just map lanelet-speed` 變更速限。
- **Problem**：匯出之前數量應該是 0；每個問題都會指出它的物件。最終判斷以 `just map check-lanelet` 為準，而不是這個分頁。
- **File → Export Lanelet2Maps** 會把 `lanelet2_maps.osm` 存到瀏覽器的下載資料夾。請把它以 `lanelet2_map.osm`（注意：沒有 `s`）存到地圖資料夾。在共用的桌面上，重複下載的檔案會命名為 `lanelet2_maps (1).osm`；請移動最新的那個：

    ```bash
    mv "$(ls -t ~/Downloads/lanelet2_maps*.osm | head -1)" $HOME/maps/corridor/lanelet2_map.osm
    ```

![速限欄位](../figures/labs/lab3/speed_limit_field_deck.webp){ width="420" }

**不要** 匯出投影器檔案：請保留 `just map downsample` 寫出的 `map_projector_info.yaml`。之後若要編輯，請匯入點雲，再匯入你的 `lanelet2_map.osm`（*File → Import Lanelet2 map*），而不是重新畫一次。

## 距離量測

*Measure distance*（*Action*）：點選兩端；結果會出現在底部列的尺規圖示旁；再按一次按鈕即可離開。可以用它量測車道寬度、轉角的空隙、與牆的間距，以及從原點到起始邊界的距離。

![距離讀數](../figures/labs/lab3/measure_readout_deck.webp){ width="360" }
