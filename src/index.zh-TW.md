<!--
Translation Metadata:
- Source file: index.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

<figure style="text-align: center">
	<img src="../figures/logo/logo_brand_gray.png" alt="The AutoSDV Project logo">
</figure>

# AutoSDV 文件

AutoSDV，即 *Autoware 軟體定義車輛*，是一個為教育與研究設計的平價自動駕駛平台：
一台你可以自己組裝、在真實戶外道路上行駛的小型車輛，執行領先的開源自動駕駛軟體
Autoware。本專案涵蓋從硬體規格到軟體的完整堆疊。

<figure style="text-align: center; margin: 1.5em auto; max-width: 640px;">
  <video autoplay loop muted playsinline style="width: 100%; border-radius: 8px;">
    <source src="../figures/coss_outdoor_run_video/coss_outdoor_run.webm" type="video/webm">
  </video>
  <figcaption>自動導航</figcaption>
</figure>

<table align="center" border="0">
  <tr>
    <td align="center" valign="middle" width="50%">
      <a href="../figures/coss_park_outdoor_daytime.png" target="_blank">
        <img src="../figures/coss_park_outdoor_daytime.png" alt="AutoSDV 日間自動駕駛運行" style="width: 100%; border-radius: 4px;"/>
      </a>
    </td>
    <td align="center" valign="middle" width="50%">
      <a href="../figures/coss_park_outdoor_night.png" target="_blank">
        <img src="../figures/coss_park_outdoor_night.png" alt="AutoSDV 夜間自動駕駛運行" style="width: 100%; border-radius: 4px;"/>
      </a>
    </td>
  </tr>
  <tr>
    <td align="center">日間運行</td>
    <td align="center">夜間運行</td>
  </tr>
</table>

## 入門路徑

### 不需要車輛的模擬

你只需要一台執行 Ubuntu 22.04 的機器：路徑規劃模擬不需要感測器、GPU 或 rosbag。

1. **[軟體安裝](getting-started/installation/overview.md)**：在 Ubuntu 或 Jetson 上
2. **[驗證安裝](getting-started/installation/verify.md)**：四項檢查
3. **[開始教學](tutorial/00-what-you-will-build.md)**：在模擬中駕駛兩次

### 組裝與駕駛車輛

1. **[車輛組裝](getting-started/hardware-assembly.md)**
2. **[軟體安裝](getting-started/installation/overview.md)**，使用 `vehicle`
   設定檔
3. **[ZED SDK 安裝](getting-started/installation/zed-sdk.md)**，如果你有 ZED 相機
4. **[在車上執行](./running/on-the-vehicle.md)**：啟動、監看與錄製

## 文件章節

- [**認識 AutoSDV**](concepts/environment.md)：軟體如何組成；閱讀時手邊要有一份儲存庫。
- [**教學**](tutorial/00-what-you-will-build.md)：依車輛啟用的順序學習這套系統，從
  桌前的兩種模擬到自動駕駛繞圈。
- [**使用手冊**](running/on-the-vehicle.md)：依子系統編排的參考資料。
- [**開發者指南**](guides/development.md)：為你自己的專案修改 AutoSDV。

## 引用

如果你在研究或教學中使用 AutoSDV，請引用：

```latex
@misc{autosdv2025,
  author = {Hsiang-Jui Lin, Chi-Sheng Shih},
  title = {AutoSDV: A Software-Defined Vehicle Platform for Research and Education},
  year = {2025},
  institution = {National Taiwan University},
  url = {https://github.com/NEWSLabNTU/AutoSDV},
  note = {Accessed: 2025-04-28}
}
```

## 取得協助

- **問題回報**：[GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
- **原始碼**：[GitHub Repository](https://github.com/NEWSLabNTU/AutoSDV)
