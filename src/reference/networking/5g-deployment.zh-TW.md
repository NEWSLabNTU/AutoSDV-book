<!--
Translation Metadata:
- Source file: 5g-deployment.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 5G/LTE 部署

如何在戶外為車輛提供私有 5G 連線，以 Ataya Harmony 系統為例。零件列在[核心組件](../hardware/core-components.md#5glte-通訊)，路由器的配線在[配線圖](../hardware/wiring-diagrams.md#5g-路由器連接)。

## 戶外設定範例

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../../../figures/5G_setup_example.webp" alt="5G 核心網路與天線設定範例">
	<figcaption>圖 1. 核心網路機箱（1）與小型基地台（2）。</figcaption>
</figure>

<figure style="width: 40%; text-align: center; margin: auto;">
	<img src="../../../../figures/vehicle_top_mount.jpg" alt="5G 行動閘道器安裝">
	<figcaption>圖 2. 車輛頂部的 5G 閘道器。</figcaption>
</figure>

訊號最遠可達 600 公尺。在該範圍內，延遲與頻寬比 Wi-Fi 更穩定。

- **把閘道器裝在車體外部。** 車體內部的收訊不良。
- **讓行駛區域保持在天線的覆蓋範圍內。** 基地台天線通常具有方向性。
- **檢查基地台附近的建築物。** 它們會影響範圍。

## 網路架構

<figure style="width: 100%; text-align: center; margin: auto;">
	<img src="../../../../figures/5G_network_architecture.png" alt="5G 網路架構">
	<figcaption>圖 3. Ataya 5G 網路架構（範例）。</figcaption>
</figure>
