<!--
Translation Metadata:
- Source file: hardware-assembly.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 車輛組裝

車輛如何在 16 × 11 × 5 英吋的底盤上組裝起來，以及如何安裝電池並開啟電源。零件請從[核心組件](../reference/hardware/core-components.md)取得，並依照[配線圖](../reference/hardware/wiring-diagrams.md)連接。

## 車輛分層

車輛分為三層，由上到下是：

- <span style="color: Yellow">黃色</span>：車載電腦、感測器與額外的安裝架。
- <span style="color: Red">紅色</span>：黃色層的電源供應。
- <span style="color: DodgerBlue">藍色</span>：動力系統與它自己的電池，因為它需要不同的電壓。

<figure style="width: 80%; text-align: center;">
	<img src="../../../figures/vehicle_parts.jpg" alt="車輛零件">
	<figcaption>圖 1. 車輛分層，由上到下：車載電腦、電源供應與動力系統。</figcaption>
</figure>

## 轉向伺服

1. 把伺服固定在底盤上。
2. 連接連桿之前先讓伺服置中：對它送出該車的 `init_steer` 計數（參閱[轉向伺服](../guides/vehicle-control/hardware.md#轉向伺服)）。
3. 在前輪指向正前方時，把伺服擺臂連接到轉向連桿。
4. 檢查車輪能到達兩端而不會卡住。

然後[校正轉向](../tutorial/09-drive-the-vehicle.md#步驟-3轉向校正)。

## 霍爾感測器與磁鐵

1. 清潔後輪的輪框。
2. 把 12 顆磁鐵沿著輪框黏上，間距均等（每 30° 一顆），且全部以相同的磁極朝向感測器。
3. 把 KY-003 模組固定在底盤上，距離磁鐵的路徑小於 5 mm。它不可以碰到車輪。
4. 在感測器通電時，用手轉動車輪。每經過一顆磁鐵，模組的 LED 必須閃爍一次。如果沒有，請調整位置或間隙。

然後在車子放在地面上時[檢查輪速](../tutorial/09-drive-the-vehicle.md#步驟-1輪速感測器檢查)。

## 電池

*上層* 電池（圖 2 中的 1）供電給電腦與感測器。*下層* 電池（2）供電給馬達與轉向。電壓與負載在[電源](../reference/hardware/wiring-diagrams.md#電源)。

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../../figures/lipo_batteries.webp" alt="鋰聚合物電池範例">
	<figcaption>圖 2. 電池範例。照片中的下層電池是 2S 電池組；車輛現在使用 3S。</figcaption>
</figure>

每顆電池都有一個黃色的 XT60 電源插頭與一個白色的 JST-XH 平衡插頭（圖 3）。把 JST-XH 插入電壓監視器（圖 4）。電壓過低時它會發出嗶嗶聲。

<figure style="width: 50%; text-align: center; margin: auto;">
	<img src="../../../figures/battery_connectors.webp" alt="電池連接器">
	<figcaption>圖 3. XT60 與 JST-XH 連接器。</figcaption>
</figure>

<figure style="width: 40%; text-align: center; margin: auto;">
	<img src="../../../figures/voltage_monitor.webp" alt="電池電壓監視器">
	<figcaption>圖 4. 電池電壓監視器。</figcaption>
</figure>

### 上層電源

!!! warning "安裝或取下電池之前，先關閉電源"

    這能保護電腦與感測器不受電壓突波影響。

1. 把電池放進電池座（圖 5 中的 1）。
2. 把電池連接到電源線（2）。
3. 打開電源開關（3，以及圖 6）。

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../../figures/battery_installation_steps.jpg" alt="上層電源啟動程序">
	<figcaption>圖 5. 上層電源：電池座（1）、電源線（2）與開關（3）。</figcaption>
</figure>

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../../figures/upper_power_switch_with_arrow.jpg" alt="打開電源開關">
	<figcaption>圖 6. 上層電源開關。</figcaption>
</figure>

### 下層電源

1. 把電池放進底層的電池座（圖 7 中的 1）。
2. 打開開關（2）。

<figure style="width: 60%; text-align: center; margin: auto;">
	<img src="../../../figures/lower_power_installation.webp" alt="下層電源啟動程序">
	<figcaption>圖 7. 下層電源：電池座（1）與開關（2）。</figcaption>
</figure>

## 安裝座

車輛有三個供感測器與通訊設備使用的安裝座：前方安裝座（1）、頂部安裝座（2）與後方安裝座（3）。圖中顯示兩種組裝。

<table align="center" border="0">
  <tbody>
    <tr>
      <td align="center" valign="bottom">
        <img src="../../../figures/sensor_mounts-1.webp" alt="感測器安裝架範例 1" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../../figures/sensor_mounts-2.webp" alt="感測器安裝架範例 2" width="80%"/>
      </td>
    </tr>
  </tbody>
</table>

各組裝搭載的設備：

<table align="center" border="0">
  <thead>
    <tr>
      <th align="center">編號</th>
      <th align="center">前方安裝座</th>
      <th align="center">頂部安裝座</th>
      <th align="center">後方安裝座</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td align="center" valign="middle" rowspan="2">1</td>
      <td align="center" valign="bottom">
        <img src="../../../figures/front_dock-1.webp" alt="前方安裝座範例 1" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../../figures/top_dock-1.webp" alt="頂部安裝座範例 1" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../../figures/rear_dock-1.webp" alt="後方安裝座範例 1" width="80%"/>
      </td>
    </tr>
    <tr>
      <td align="center">Seyond Robin-W LiDAR</td>
      <td align="center">MOXA 5G 模組</td>
      <td align="center">LiDAR Ethernet 轉接器</td>
    </tr>
    <tr>
      <td align="center" valign="middle" rowspan="2">2</td>
      <td align="center" valign="bottom">
        <img src="../../../figures/front_dock-2.webp" alt="前方安裝座範例 2" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../../figures/top_dock-2.webp" alt="頂部安裝座範例 2" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../../figures/rear_dock-2.webp" alt="後方安裝座範例 2" width="80%"/>
      </td>
    </tr>
    <tr>
      <td align="center">Velodyne LiDAR 轉接器</td>
      <td align="center">Velodyne 32C LiDAR</td>
      <td align="center">導航感測器套件</td>
    </tr>
  </tbody>
</table>

常見的組合在[車輛組裝變體](../platform-models.md)。
