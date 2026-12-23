<!--
Translation Metadata:
- Source file: platform-models.md
- Last synced: 2026-12-23
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 車輛組裝變體

四種組裝共用底盤、電腦、相機與動力系統，差別在於 LiDAR 與 5G 路由器。

| | 基礎型 | 360° LiDAR 型 | 固態型 | 聯網型 |
|---|---|---|---|---|
| **LiDAR** | 無 | Velodyne VLP-32C 或 VLP-16 | Seyond Robin-W | Seyond Robin-W |
| **5G 路由器** | 否 | 否 | 否 | 是 |
| **頂部安裝座** | 空閒 | LiDAR | 空閒 | 5G 路由器 |
| **前方安裝座** | 空閒 | 空閒 | LiDAR | LiDAR |
| **`sensor_suite`** | 未隨附 | `vlp32c_zed`、`vlp16_zed` | `robin_zed` | `robin_zed` |
| **NDT 定位** | 否 | 是 | 是，但視野較窄 | 是，但視野較窄 |
| **電池續航力** | 40 分鐘 | 40 分鐘 | 40 分鐘 | 40 分鐘 |

<table align="center" border="0" style="margin: 2em 0;">
  <tr>
    <td align="center" valign="bottom">
      <a href="../../figures/model_robin-w.webp" target="_blank">
        <img src="../../figures/model_robin-w.webp" alt="Robin-W 固態 LiDAR 套件" width="80%"/>
      </a>
    </td>
    <td align="center" valign="bottom">
      <a href="../../figures/model_velodyne_32c.webp" target="_blank">
        <img src="../../figures/model_velodyne_32c.webp" alt="Velodyne 32C LiDAR 套件" width="80%"/>
      </a>
    </td>
    <td align="center" valign="bottom">
      <a href="../../figures/model_cube1_moxa-5g.webp" target="_blank">
        <img src="../../figures/model_cube1_moxa-5g.webp" alt="Blickfeld Cube1 + MOXA 5G 套件" width="80%"/>
      </a>
    </td>
  </tr>
  <tr>
    <td align="center">
      <b>Robin-W 固態 LiDAR 套件</b>
    </td>
    <td align="center">
      <b>Velodyne 32C LiDAR 套件</b>
    </td>
    <td align="center">
      <b>Cube1 LiDAR + MOXA 5G 套件</b>
    </td>
  </tr>
</table>

零件：[核心組件](reference/hardware/core-components.md)。視野、範圍與驅動程式支援：[感測器能力對照表](reference/hardware/sensor-capability-matrix.md)。

## 基礎型

<figure style="width: 50%; text-align: center; margin: auto;">
	<img src="../../figures/vehicle_side_1.png" alt="基礎型">
	<figcaption>不含 LiDAR 的基礎車輛</figcaption>
</figure>

電腦、相機與動力系統，可加上你自己的感測器。每一種隨附的[定位方法](guides/localization-methods.md)都需要 LiDAR，所以加上之前這種組裝無法定位；參閱[新增感測器](guides/sensor-integration/adding-sensor.md)。

## 360° LiDAR 型

頂部安裝座上的旋轉式 Velodyne 能看見車子四周，適合建圖與 NDT 定位。

<div class="grid" markdown style="grid-template-columns: repeat(3, 1fr);">

![car A，側面](figures/vehicles/car-a/side.webp)

![car A，前方斜側](figures/vehicles/car-a/front-three-quarter.webp)

![car A，後方斜側](figures/vehicles/car-a/rear-three-quarter.webp)

![car A，正面](figures/vehicles/car-a/front.webp)

![car A，背面](figures/vehicles/car-a/rear.webp)

![car A，俯視](figures/vehicles/car-a/top.webp)

</div>

*實例 `car_a`：頂部安裝架上的 Velodyne VLP-16、前方的 ZED X Mini、LiDAR 下方的 Jetson AGX Orin。*

## 固態型

前方安裝座上的 Seyond Robin-W（實例 `car_b` 與 `car_c`）：沒有活動零件、點密度高，但只能看見前方 120°。NDT 定位可以運作；在室內需要比預設更密的輸入，參閱[路線規劃與自動駕駛](tutorial/13-ndt-lap.md)。

## 聯網型

固態型組裝在頂部安裝座加上 5G 路由器（取代頂部 LiDAR），用於遠端連線到車輛。

- 重 11.3 kg，比沒有 5G 套件時重 33%。
- 需要 5G/LTE 數據方案或私有 5G 網路；參閱 [5G/LTE 部署](reference/networking/5g-deployment.md)。
- 頁面上方的照片顯示它搭載 Blickfeld Cube1，該型號已停產。

## 相關頁面

- [車輛組裝](getting-started/hardware-assembly.md)：組裝說明
- [軟體安裝](getting-started/installation/overview.md)：軟體設定
