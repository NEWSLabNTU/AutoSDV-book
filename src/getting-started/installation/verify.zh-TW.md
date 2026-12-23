<!--
Translation Metadata:
- Source file: verify.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 驗證安裝

四個快速檢查，確認軟體確實在磁碟上，而且 ROS 看得見。它們都不會啟動車輛堆疊；
那由[教學](../../tutorial/00-what-you-will-build.md)來做。

## 1. 設定狀態

```bash
./setup.sh --status
```

你選取過的步驟都不應該顯示為缺少；刻意跳過的步驟（沒有 ZED 相機時的 `zed-sdk`）
顯示為未安裝才是正確的。它會盡可能讀取機器狀態，所以和你的記憶不一致時，通常是
它對。

## 2. Autoware 位置

```bash
ls /opt/autoware/1.5.0/setup.bash      # 環境腳本
ls data/autoware_data | head           # 可寫入的模型樹
```

兩者都必須存在。缺少第二個（設定程式建立的符號連結樹），感知模組會在每次啟動時
重新建置模型。

## 3. ROS 套件可見性

```bash
source /opt/autoware/1.5.0/setup.bash  # 包含 ROS 2
source install/setup.bash              # 你剛建置好的工作空間

ros2 pkg list | wc -l                  # 應該是數百，不是零
ros2 pkg list | grep autosdv           # 本專案的套件
ros2 pkg prefix autoware_launch        # Autoware，來自 Debian 安裝
```

`grep autosdv` 應該列出啟動器、感測器套件與車輛套件。如果連 `ros2` 都找不到，
就是環境沒有 source；見[環境設定](../../concepts/environment.md)。

## 4. Rust 套件建置

```bash
ls install/cuda_ndt_matcher
```

這一項會安靜地失敗：少了 Rust 工具鏈或 colcon 外掛，colcon 會跳過它，仍然回報
成功（[修正方式](./recommended.md#建置成功後缺少-cuda_ndt_matcher)）。

## 示範檢查

```bash
just demo check
```

會回報 rosbag、地圖、建置結果、`play_launch`、CUDA 工具鏈與你的 GPU 是否相容，
以及是否有可用的顯示器。失敗時見[疑難排解](./recommended.md#疑難排解)。

接著去看[教學](../../tutorial/00-what-you-will-build.md)：只要它的路徑規劃模擬
（不需要感測器、GPU 或下載）能開到目標點，底下每一層就都是好的。
