<!--
Translation Metadata:
- Source file: overview.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 軟體安裝

## 與 Autoware 安裝方式的差異

Autoware 官方文件要你複製工作空間、對數十個儲存庫執行 `vcs import`，再花一小時以上
`colcon build`。**AutoSDV 不這樣做。** Autoware 以 **Debian 套件**安裝到
`/opt/autoware/1.5.0`，版本鎖定在 [`versions.yaml`]([[ autosdv_src ]]/versions.yaml)，所以你的機器上不編譯
任何 Autoware 程式碼；在 Orin 上從原始碼建置要數小時。**AutoSDV 本身仍然要編譯**：
`src/` 是一個 colcon 工作空間，由 `just build` 建置。

結果是底層為二進位 Autoware、上層為原始碼工作空間，由[環境設定](../../concepts/environment.md)
中的兩行 `source` 接起來。之後若出現「package not found」，請讀那一頁。

## 目標機器

| 機器 | 用途 | 方法 |
|---|---|---|
| Ubuntu 22.04 筆電或桌機；GPU 非必要，20 GB 可用空間（[機器需求](../requirements.md)） | 模擬與開發 | [推薦安裝方式](./recommended.md) |
| NVIDIA Jetson AGX Orin 64GB（[車輛組裝](../hardware-assembly.md)） | 車輛 | [推薦安裝方式](./recommended.md) |
| 任何筆電：Windows、macOS（含 Apple Silicon）或 Linux | 只跑模擬，主機上不安裝任何東西 | [桌面容器](../../running/container.md) |

如果你只想執行模擬（工作坊、課堂、第一次試用），[桌面容器](../../running/container.md)
只需一行指令，不需要 ROS 2、Autoware 或編譯；本頁其餘部分可以跳過。
[手動環境設定](./manual-environment.md)適合需要客製化配置的進階使用者。

## 作業系統準備

### NVIDIA Jetson AGX Orin

1. 下載並安裝 [NVIDIA SDK Manager](https://developer.nvidia.com/sdk-manager)
2. 燒錄 Jetson，設定如下：
   - **JetPack SDK 6.2.2 或更新**（這是下限，不是確切版本）
   - 勾選所有 CUDA 與 TensorRT 套件
   - 目標選外接 NVMe SSD，不要用內建 eMMC

板子開起來後，**要看的是 L4T 版本，不是 JetPack 版本**：

```bash
head -1 /etc/nv_tegra_release     # "# R36 (release), REVISION: 5.0" -> L4T 36.5.0
```

JetPack 的修訂號在 6.2 系列內部跨越了一個 L4T **次版本**（[NVIDIA 的對應
表](https://developer.nvidia.com/embedded/jetpack-archive)）：

| JetPack | L4T | |
|---------|-----|---|
| 6.2 | 36.4.3 | 低於下限 |
| 6.2.1 | 36.4.4 | 低於下限 |
| **6.2.2** | **36.5.0** | 下限 |
| 6.2.3 | 36.5.2 | 可以 |

有三件事看的是 L4T 號碼：[ZED SDK 安裝檔](./zed-sdk.md)按 L4T 次版本發佈、NVIDIA
的 Jetson apt pocket 是 `r36.5`，以及預先建置的 TensorRT 引擎集以 L4T 為鍵。下限
版本的板子不會命中從 JetPack 6.2.1 發佈的引擎集，第一次會自己建置，約一小時
（[TensorRT 引擎](./recommended.md#tensorrt-引擎)）。arm64 版 Autoware 套件的後綴
`jetpack62` 指的是 6.2 系列，其中包含 6.2.2。

### Ubuntu 22.04 PC

1. 安裝 Ubuntu 22.04 LTS
2. 安裝 NVIDIA 驅動程式（版本 550 或更高）：
   ```bash
   sudo apt update
   sudo apt install nvidia-driver-550
   ```
3. 使用 deb（網路）安裝程式安裝 **CUDA 12.x**
4. 安裝 **TensorRT 10.x**

!!! warning "TensorRT 必須是 10.x，不是 8.x"

    Autoware 1.5.0 對 `libnvinfer.so.10` 連結。使用 TensorRT 8.6
    （`libnvinfer.so.8`）時，感知模組會載入失敗，而錯誤訊息指向某個共享物件而非
    真正的原因。要查看你的安裝需要什麼：

    ```bash
    ldd /opt/autoware/1.5.0/lib/libtensorrt_ops.so | grep nvinfer
    # libnvinfer.so.10 => ...
    ```

    以及 CUDA 主版本：

    ```bash
    ldd /opt/autoware/1.5.0/lib/libautoware_lidar_centerpoint_cuda_lib.so \
      | grep -E 'cublas|cudart'
    # libcublas.so.12 => ...
    ```

    任何提供這些 soname 的 CUDA 12.x 與 TensorRT 10.x 都可以；修訂版本並不重要。

## ZED SDK 安裝（僅限 ZED 相機）

如果你有 ZED 相機，請在繼續之前手動安裝 ZED SDK；安裝腳本不會安裝它。見
[ZED SDK 安裝](./zed-sdk.md)。

## 下一步

[推薦安裝方式](./recommended.md)。
