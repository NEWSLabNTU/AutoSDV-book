<!--
Translation Metadata:
- Source file: recommended.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 推薦安裝方式

請先完成[作業系統準備](./overview.md#作業系統準備)。

## 複製儲存庫

工作空間大部分由子模組組成，請以遞迴方式複製：

```bash
cd ~
git clone --recursive https://github.com/NEWSLabNTU/AutoSDV.git
cd AutoSDV
```

如果你已經在沒有 `--recursive` 的情況下複製了：

```bash
just checkout    # git submodule update --init --recursive --checkout
```

## 設定程式

```bash
./setup.sh
```

選一個設定檔並確認；在那之前不會安裝任何東西。

| 設定檔 | 適用對象 |
|--------|----------|
| `dev` | 開發工作站：建置、模擬與執行所需的一切 |
| `vehicle` | 車上電腦：`dev` 的內容，再加上 u-blox GNSS 的 udev 規則 |
| `ci` | 只做建置的自動化。**不含 Autoware**，所以不是你在筆電上要的 |

無人值守：

```bash
./setup.sh --run --profile dev --yes
```

選單以一行說明每個步驟。有兩個步驟要你選擇：

- **TensorRT 引擎**：下載為這台機器發佈的那一份（約 30 秒，預設），或在本機建置
  （Orin 上約一小時）。找不到符合你硬體的版本時會改為建置。
- **ZED SDK**：只檢查、不安裝，因為 Stereolabs 沒有提供 apt 套件。有 ZED 相機時，
  流程結束會告訴你要下載什麼，見[ZED SDK 安裝](./zed-sdk.md)。沒有就忽略它。

## 建置

完整的 colcon 指令：

```bash
source /opt/autoware/1.5.0/setup.bash
colcon build --base-paths src --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --cargo-args --release
```

| 旗標 | 作用 |
|------|------|
| `--base-paths src` | 只建置 `src/` 底下的套件 |
| `--symlink-install` | 以符號連結安裝，因此改 YAML、XML 與 Python 不必重新建置 |
| `--cmake-args -DCMAKE_BUILD_TYPE=Release` | 最佳化的 C++ |
| `--cargo-args --release` | 最佳化的 Rust；`CMAKE_BUILD_TYPE` 傳不到 cargo，而未最佳化的 `cuda_ndt_matcher` 大約慢 15 倍 |

`just build` 執行的就是上面那串，連 source 都包含在內：

```bash
just build
```

預期花幾分鐘，最後出現 `Summary:` 且沒有失敗的套件；stderr 上的警告是正常的。

## 下一步

[驗證安裝](./verify.md)（一分鐘的檢查），接著是
[教學](../../tutorial/00-what-you-will-build.md)，其中的模擬才是安裝成功的真正證明。

---

## 選用設定

### 以 direnv 自動載入環境

AutoSDV 的 `.envrc` 會在你進入該目錄時啟用環境：

```bash
sudo apt install direnv
echo 'eval "$(direnv hook bash)"' >> ~/.bashrc   # 或你所用 shell 的對應寫法
source ~/.bashrc

cd ~/AutoSDV
direnv allow
```

不用 direnv 的話，每開一個新終端機就 source 這兩行
（[環境設定](../../concepts/environment.md)說明它們）：

```bash
source /opt/autoware/1.5.0/setup.bash   # 包含 ROS 2
source install/setup.bash               # 第一次建置之後
```

### 命令列上的 [`setup.sh`]([[ autosdv_src ]]/setup.sh)

```bash
./setup.sh --status                      # 裝了什麼，會實際檢查機器
./setup.sh --list                        # 每個步驟，以及它是否適用於這台機器
./setup.sh --rerun opencv                # 只重跑某一個步驟
./setup.sh --run --dry-run --profile ci  # 印出會做什麼，不安裝任何東西
./setup.sh --plain                       # 編號選單，當 curses 無法驅動終端機時
```

`--status` 能檢查機器時就檢查，而且**以機器的答案為準**，而非它自己的紀錄。因此你
安裝過的步驟可能顯示為未安裝，而且是對的：重開機會讓 loopback 失去 `MULTICAST`
旗標、JetPack OTA 會替換掉 OpenCV 標頭檔、Autoware 升級會讓鏡像的模型樹失效。

### TensorRT 引擎

如果你跳過了引擎步驟：

```bash
just engines          # 取用為這台機器發佈的引擎，沒有才自行建置
just build-engines    # 直接在本機建置，忽略已發佈的版本
```

兩者都可以安全地重複執行，中斷的下載會續傳。引擎同時綁定 GPU **與** TensorRT
版本：無法取自在別處建置的映像檔，且在 Autoware 或 JetPack 升級後必須重做。

## 疑難排解

### 缺少套件導致的建置失敗

通常是 rosdep 尚未解析的相依：

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 建置成功後缺少 `cuda_ndt_matcher`

缺少 Rust 工具鏈或 `colcon-cargo-ros2`，colcon 默默略過了該套件：

```bash
./setup.sh --rerun rust
./setup.sh --rerun colcon-cargo-ros2
just build
```

### ROS 2 節點啟動失敗

如果什麼都起不來，是核心 socket 緩衝區太小：

```bash
./setup.sh --rerun cyclonedds-sysctl
```

### 重開機後的節點探索失敗

loopback 介面失去了 `MULTICAST` 旗標：

```bash
./setup.sh --status          # multicast-lo 會回報為未滿足
./setup.sh --rerun multicast-lo
```

### 每次啟動都重新編譯感知模型

可寫入資料樹不存在，或在 Autoware 升級後過時：

```bash
just setup-autoware-data
```

### CUDA 或 TensorRT 問題

檢查你的 Autoware 實際需要什麼：

```bash
ldd /opt/autoware/1.5.0/lib/libtensorrt_ops.so | grep nvinfer
# libnvinfer.so.10  -> 你需要 TensorRT 10.x，不是 8.x
nvidia-smi
```

## 取得協助

- [AutoSDV GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
