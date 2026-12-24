<!--
Translation Metadata:
- Source file: zed-sdk.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# ZED SDK 安裝

ZED SDK 提供 ZED 立體相機（標準的 ZED X Mini、ZED 2/2i）與 ZED Link 擷取卡的驅動與
API。**這一步由你手動安裝**：Stereolabs 只提供需要接受專有授權的自解壓安裝程式，
因此 [`setup.sh`]([[ autosdv_src ]]/setup.sh) 只檢查它、並告訴你該下載什麼。

只用 LiDAR 時可以跳過：`zed_components` 會自行跳過，工作空間其餘部分照常建置。

## 所需版本

| 元件 | 版本 |
|------|------|
| ZED SDK | 5.4.1 |
| ZED ROS 2 wrapper | 5.4.1（我們 fork 的 `autosdv-5.4.1` 分支，rebase 到 `v5.4.1`） |

`zed_components` 對著 SDK 的標頭檔編譯，所以版本不一致會建置或執行失敗。這一對
版本記錄在 [`versions.yaml`]([[ autosdv_src ]]/versions.yaml) 的 `zed:` 之下；要升就兩個一起升。

## 先備條件

- Ubuntu 22.04，已安裝 NVIDIA 驅動與 CUDA 12（Autoware 鎖定的版本），或
- 達到本專案下限的 Jetson：**JetPack 6.2.2 或更新**，也就是 L4T 36.5

## 步驟 1：檢查

```bash
./setup.sh --run --only zed-sdk --yes
```

它會印出已安裝的版本，否則印出適合這台機器的下載連結。

## 步驟 2：下載

| 機器 | 安裝檔 |
|------|--------|
| amd64、Ubuntu 22.04、CUDA 12 | <https://download.stereolabs.com/zedsdk/5.4/cu12/ubuntu22> |
| Jetson、L4T 36.5（JetPack 6.2.2 以上，本專案鎖定的版本） | <https://download.stereolabs.com/zedsdk/5.4/l4t36.5/jetsons> |
| Jetson、L4T 36.4（JetPack 6.2 或 6.2.1，低於下限） | <https://download.stereolabs.com/zedsdk/5.4/l4t36.4/jetsons> |

請收藏這些穩定的轉址連結，而不是它們轉到的帶版號檔案。在 Jetson 上請依 L4T 而非
JetPack 選擇（6.2.1 是 L4T 36.4，6.2.2 是 L4T 36.5）：

```bash
head -1 /etc/nv_tegra_release     # "# R36 (release), REVISION: 5.0" -> L4T 36.5
```

## 步驟 3：安裝

把 `URL` 設為步驟 2 中你機器那一列的網址，再執行安裝程式：

```bash
URL='https://download.stereolabs.com/zedsdk/5.4/cu12/ubuntu22'      # amd64
# URL='https://download.stereolabs.com/zedsdk/5.4/l4t36.5/jetsons'  # Jetson, L4T 36.5
curl -fsSL -o zed_sdk.run "$URL"
chmod +x zed_sdk.run
./zed_sdk.run
```

接受授權、安裝工具與 Python API；若要使用物件偵測，允許下載 AI 模型。約需 10-20
分鐘。

## 步驟 4：確認

```bash
./setup.sh --rerun zed-sdk     # "ZED SDK 5.4.1 is installed at /usr/local/zed."
just build                     # 這時才會建置 zed_components
```

`./setup.sh --status` 和建置一樣讀取 SDK 的 cmake 版本檔，所以版本不對會回報為
未安裝。

## amd64 安裝檔中的 TensorRT 10.9

amd64 版安裝檔附帶 TensorRT 10.9，但 Autoware 的感知需要**恰好** 10.8；否則它會
丟棄快取的引擎，每次啟動都重建全部五個模型。`tensorrt-runtime` 步驟把 10.8 裝在
獨立前綴下，由 [`scripts/env.sh`]([[ autosdv_src ]]/scripts/env.sh) 只為 AutoSDV 的程序排在前面，系統的 10.9
則留給 ZED SDK：

```bash
./setup.sh --run --only tensorrt-runtime --yes
```

## ZED Link 驅動程式安裝（選用）

ZED X 相機接在 ZED Link 擷取卡上時（Mono：一台相機、Duo：最多四台、Quad：最多八台）。在 Jetson AGX Orin 開發套件上，Duo 或 Quad 插在相機連接器插槽，而不是 PCIe 插槽，電源也由套件供應：

1. 從 [Stereolabs 的驅動程式頁面](https://www.stereolabs.com/developers/drivers)
   下載符合你擷取卡型號與 L4T 版本（`cat /etc/nv_tegra_release`）的驅動程式。檔名形如
   `stereolabs-zedlink-<model>_<version>-<deserializer>-L4T<l4t>_arm64.deb`。
2. 安裝下載的套件，然後重新開機：

```bash
sudo dpkg -i ./<downloaded-driver>.deb
sudo reboot
```

3. 先確認驅動程式已載入，再確認 SDK 看得到相機：

```bash
sudo dmesg | grep zedx
/usr/local/zed/tools/ZED_Explorer --all
```

## 疑難排解

### 找不到 CUDA

```bash
nvcc --version
nvidia-smi
```

任何 CUDA 12 都符合 Autoware 的鎖定（`versions.yaml` 的 `nvidia_amd64.cuda`）。它
來自 JetPack，在工作站上則來自主機映像或 NVIDIA 的 apt 套件庫；`setup.sh` 不安裝
CUDA，因為那會改動 `/usr/local/cuda`，影響這台機器上的每一個使用者。

### Python 相依套件

安裝程式可能會安裝 Python 套件。numpy 應解析到 `~/.local` 或 `/usr/lib`，而不是
可能造成衝突的 `/usr/local`：

```bash
python3 -c "import numpy; print(numpy.__file__)"
```

### 未偵測到相機

```bash
# 列出 SDK 看得到的相機（USB 與 ZED Link）
/usr/local/zed/tools/ZED_Explorer --all

# USB 型號（ZED 2/2i）：檢查連線
lsusb | grep -i stereo

# 將使用者加入 video 群組
sudo usermod -aG video $USER

# 重新載入 udev 規則
sudo udevadm control --reload-rules
sudo udevadm trigger

# 登出再登入，讓群組變更生效
```

## 下一步

[推薦安裝方式](./recommended.md)。
