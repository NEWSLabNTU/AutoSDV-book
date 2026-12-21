<!--
Translation Metadata:
- Source file: index.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

<figure style="text-align: center">
	<img src="../figures/logo/logo_brand_gray.png" alt="The AutoSDV Project logo">
</figure>

# AutoSDV 文件

歡迎來到 AutoSDV 文件。

AutoSDV 專案，即 *Autoware 軟體定義車輛*，提供了一個經濟實惠的自動駕駛平台，配備實用的車輛設備，專為教育和研究機構設計。本專案讓你能夠在家中建置自動駕駛平台，並在真實的戶外道路環境中使用。採用領先的開源自動駕駛軟體專案 Autoware 驅動，為車輛軟體提供極大的靈活性和可擴展性。

AutoSDV 提供從硬體規格到軟體實作的完整堆疊，使用業界標準工具和實踐，為真實世界的自動駕駛系統提供易於接觸的切入點。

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

你只需要一台執行 Ubuntu 22.04 的機器，其餘什麼都不用。路徑規劃模擬不需要感測器、
不需要 GPU，也不需要 rosbag。

1. **[軟體安裝](getting-started/installation/overview.md)**：在 Ubuntu 或 Jetson
   上設定環境
2. **[驗證安裝](getting-started/installation/verify.md)**：四項檢查，依它們能證明
   的事情排序
3. **[開始教學](tutorial/00-what-you-will-build.md)**：在模擬中駕駛兩次，並理解
   每一次各自教你什麼
4. **[認識 AutoSDV](concepts/environment.md)**：環境、啟動檔與 Autoware 管線，
   對照你剛剛執行過的檔案來讀

### 組裝與駕駛車輛

1. **[車輛組裝](getting-started/hardware-assembly.md)**：組裝車輛平台
2. **[軟體安裝](getting-started/installation/overview.md)**：使用 `vehicle`
   設定檔
3. **[ZED SDK 安裝](getting-started/installation/zed-sdk.md)**：如果你有 ZED 相機
4. **[在車上執行](./running/on-the-vehicle.md)**：啟動系統、監看與錄製資料

## 文件章節

- [**認識 AutoSDV**](concepts/environment.md)：軟體如何組成，包括環境、啟動檔與
  Autoware 管線。每一頁都會請你打開某個路徑或執行某道指令，所以閱讀時手邊要有一份
  儲存庫。
- [**教學**](tutorial/00-what-you-will-build.md)：依照車輛啟用的順序學習這套系統，
  從在桌前執行兩種模擬，到在車上完成自動駕駛繞圈與遇障礙物停車。
- [**使用手冊**](running/on-the-vehicle.md)：依子系統編排的參考資料，涵蓋執行、
  車輛、感測、定位、規劃、控制與安全。需要查詢時請看這裡。
- [**開發者指南**](guides/development.md)：為你自己的專案修改 AutoSDV，涵蓋原始碼
  結構、設定、除錯，以及新增感測器與估測器。

## 引用

如果你在研究或教育專案中使用 AutoSDV，請使用以下 BibTeX 條目引用我們的工作：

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

- **文件**：你正在閱讀！
- **問題回報**：[GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
- **原始碼**：[GitHub Repository](https://github.com/NEWSLabNTU/AutoSDV)

---

*本文件由 AutoSDV 專案團隊維護。*
