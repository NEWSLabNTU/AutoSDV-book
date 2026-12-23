<!--
Translation Metadata:
- Source file: development.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 開發指南

## 程式碼開發

- **[原始碼說明](./source-code.md)**：儲存庫的結構
- **[版本控制](./version-control.md)**：超專案與其子模組

## 系統設定

- **[預設組態](./presets.md)**：`perception_preset` 與 `localization_preset`
- **[定位方法](./localization-methods.md)**：`pose_source` 的各個選項
- **[地圖](./maps.md)**：每種方法需要的地圖，以及如何建立與驗證
- **[CUDA 點雲管線](./sensor-integration/lidar.md#前處理鏈)**：GPU 前處理

## 感測器與車輛

- **[感測器整合](./sensor-integration/using-sensors.md)**：感測器、
  它們的驅動程式與設定
- **[車輛控制](./vehicle-control/overview.md)**：控制系統、其硬體與調校

## 工作習慣

**從 git 讀取設定，而不是從子模組的工作樹。** 工作樹可能領先於、落後於、或
完全無關於超專案固定的那個 commit，因此從它得出的結論可能是關於一份別人根本
沒有的程式碼。**先推送子模組，再推送它的 pin**；參閱
[版本控制](./version-control.md#子模組提交)。
