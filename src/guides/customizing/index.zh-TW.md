<!--
Translation Metadata:
- Source file: index.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 客製化 AutoSDV

為你自己的專案修改 AutoSDV 時該改哪裡，以及如何把一個想法變成別人也能重現的結果。這些頁面假設你已經走過[教學](../../tutorial/00-what-you-will-build.md)。

| 頁面 | 回答的問題 |
|---|---|
| [設定的解析順序](settings.md) | 參數來自哪個檔案，以及如何修改它 |
| [啟動與行駛除錯](debugging.md) | 車為什麼無法進入自動駕駛或不肯行駛 |
| [擴充感知與定位](extending.md) | 你自己的偵測器、模型或姿態估測器接在哪裡 |
| [窄車道規劃秘訣](planning-recipes.md) | 適用 1 m 車道、測試過的規劃數值 |

## 可客製化的部分

| 位置 | 是什麼 | 可以編輯嗎？ |
|---|---|---|
| `/opt/autoware/1.5.0/` | 官方的 Autoware 1.5.0，由 Debian 套件安裝 | **不行**：屬於 root，而且必須維持為乾淨的上游基準 |
| `src/`（非子模組） | AutoSDV 自己的套件：啟動檔、參數檔、地圖、工具 | 可以，在你的 fork 中 |
| `src/...` 子模組 | 驅動程式、Autoware 套件的 fork、各車參數 | 可以，但推送時必須保持同步（見下文） |
| `data/`、`play_log/`、`tmp/`、`build/`、`install/` | 資料、日誌與建置產物 | 資料可以；其餘是產生出來的 |

AutoSDV 對 Autoware 行為的每一項修改都位於 `src/` 之下：啟動檔與參數檔在 [`src/launcher/autosdv_launch/`]([[ autosdv_src ]]/src/launcher/autosdv_launch)，即[`autoware_launch` 的 fork](settings.md#autoware_launch-的-fork)；打過補丁的套件則是子模組。在 `/opt/autoware/1.5.0` 上重現的錯誤就是上游的錯誤。

## Fork 工作流程

在 AutoSDV 的 fork 中工作，使用從 `develop` 開出的分支：

```bash
cd ~/AutoSDV                 # 進入複製目錄，讓 direnv 載入它的環境
git fetch https://github.com/NEWSLabNTU/AutoSDV.git develop
git switch -c my-project FETCH_HEAD
git submodule update --init --recursive
just build
direnv reload
git push -u origin my-project
```

更改任何東西之前，先執行 `just sim planning map_path:=MAP_DIR`，在 RViz 中設定初始姿態與目標，並在第二個終端機執行 `just tool preflight`。車輛行駛後每一步都應該顯示 PASS；若否，參閱[除錯](debugging.md)。

**每個供堆疊使用的終端機，都要用 `cd` 進入這份複製來開啟。**direnv 也會選定 DDS 中介軟體，而使用不同中介軟體的終端機看不到彼此的主題。

### 子模組推送順序

先推送子模組，再推送它的釘選（[版本控制](../version-control.md#子模組提交)）。這些子模組指向你無法推送的 `NEWSLabNTU` 儲存庫，所以請 fork 你要修改的那一個，並讓你的 AutoSDV fork 指向它：

```bash
git submodule set-url src/param/autoware_individual_params https://github.com/<you>/autoware_individual_params.git
git -C src/param/autoware_individual_params remote set-url origin https://github.com/<you>/autoware_individual_params.git

# 1. 在子模組內的分支上提交並推送（絕不在 detached HEAD 上）
cd src/param/autoware_individual_params
git switch -c my-project
git commit -am "my_car: ..."
git push -u origin my-project
cd -

# 2. 之後才在母儲存庫記錄新的釘選（與新的 URL）
git add .gitmodules src/param/autoware_individual_params
git commit -m "Point individual_params at our fork; my_car: ..."
git push
```

提交釘選之前，檢查有沒有 `+`，它標出取出內容與釘選不同的子模組：

```bash
git submodule status --recursive | grep '^+'
```

大多數專案工作不需要修改子模組：啟動檔與參數檔都在儲存庫內的 [`src/launcher/`]([[ autosdv_src ]]/src/launcher) 之下。例外是位於 [`src/vehicle/autosdv_vehicle_launch`](https://github.com/NEWSLabNTU/autosdv_vehicle_launch/tree/74bf51356db4c721a799f025149472d4daa8ba4a) 的七個[RC 規劃檔](settings.md#rc-規劃檔)，以及位於 [`src/param/autoware_individual_params`](https://github.com/NEWSLabNTU/autoware_individual_params/tree/09eba9be97c96a7405579c50a995bf9ab1ce005d) 的各車數值。

### 自訂套件

把它放在 `src/` 之下，並以 `just build` 所用的旗標只建置那個套件：

```bash
mkdir -p src/project && cd src/project
ros2 pkg create --build-type ament_python my_pkg
cd ../..
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select my_pkg
direnv reload
```

有了 `--symlink-install`，對 YAML、XML 與 Python 檔的編輯會在下次啟動時生效；*新*檔案需要重新建置它的套件。

## 專案規劃

### 專案類型

| 類型 | 例子 | 儲存庫中的切入點 |
|---|---|---|
| 評估既有方法 | 在相同的錄製圈數上比較各種定位方法，或比較 CPU 與 CUDA 點雲管線 | `pose_source:=cuda_ndt\|ndt\|mcl`、`localization_preset:=default\|eagleye\|indoor`、`pointcloud_backend:=cpu\|cuda`、`localization_pointcloud_backend:=cpu\|cuda`；以 `just map replay` 重播 |
| 新方法 | 適合 1 m 車道的規劃器調校、新的姿態估測器、控制器的增益排程 | [設定層級](settings.md#設定層級)；[規劃秘訣](planning-recipes.md)；`pose_source_package`；你自己的套件 |
| 整合感測器或模型 | 物件能到達規劃的相機偵測器；新的感測器 | [感知接入點](extending.md)；`sensor_suite`、`camera_model`、`lidar_model`；TensorRT 引擎 |

進行評估時，bag 只錄一次，然後在每種設定下重播相同的 bag。請設定 MCL 的種子（`mcl_random_seed:=1`），否則同一份 bag 的兩次執行會不同。

### 量測

| 問題 | 工具 |
|---|---|
| 姿態有多好，多次執行相比如何？ | `just map replay my_car MAP_DIR BAG` 結束時會給出定位報告；其他腳本見[定位診斷](../localization-diagnostics.md)。`compare_ndt_runs.py` 需要 bag 中含有 `/localization/pose_estimator/pose`，而 `just map` 的主題清單並未包含它 |
| 它在 Jetson 上花了多少資源？ | `scripts/profiling/jetson_gpu_sampler.py -o tmp/gpu.csv`；[`scripts/profiling/host_resource_sampler.py`]([[ autosdv_src ]]/scripts/profiling/host_resource_sampler.py)；[`scripts/profiling/README.md`]([[ autosdv_src ]]/scripts/profiling/README.md) |
| 車輛做了什麼？ | 該次執行的 bag：`just map record --vehicle-id my_car --kind run --map MAP_DIR`；它的主題清單是 [`src/map/autosdv_map_tools/config/record/run_topics.txt`]([[ autosdv_src ]]/src/map/autosdv_map_tools/config/record/run_topics.txt) |

**為每一次量測的執行，記下提交雜湊值與確切的命令列。**

### 專案計畫內容

- **問題**，以及能回答它的量。
- **基準**：今天的提交與啟動參數，以和你的修改相同的方式量測。
- **切入點**：你要修改的地方；修改 Autoware 自己的程式碼，需要說明如何在你的 fork 中保存。
- **資料**：哪些 bag、地圖與執行，有多少，在什麼條件下錄製。
- **指標與它的工具**，在看到結果之前就決定。
- **運算代價**：在已經執行整個堆疊的 Jetson Orin 上要花多少資源，以及如何量測。
- **備案**：主要想法行不通時怎麼辦。

### Autoware 升級

`develop` 維持在 Autoware 1.5.0。分支 `feature/autoware-2.1.0` 上可選用的 Autoware 2.1.0 移植只在工作站上驗證過，從未在車上驗證；它與 1.5.0 並存安裝，並建置到自己的目錄（`build-2.1.0/`、`install-2.1.0/`），設定方式見該分支的文件。它提供：

- **Diffusion Planner**：學習式的軌跡產生器（Zheng et al., ICLR 2025, arXiv:2501.15564），以公共道路上的全尺寸車輛訓練，與 1 m 車道相去甚遠。**安全：**使用它時，以規則為基礎的規劃管線（包括速度平滑器與障礙物停車）不會啟動，因此沒有任何東西執行 AutoSDV 的整體速限。在任何實車執行之前，請自行設定速度上限，並在模擬中檢查它。
- **方向切換**（在 lanelet 的尖點處倒車），用於三點迴轉；在路徑規劃模擬器與 RC 模擬器中通過，未在車上測試。
- 一個由產生器與選擇器組成的規劃框架，可以接上你自己的軌跡產生器。

BEVFusion、TransFusion、StreamPETR、FRNet 等學習式感知模型已隨 1.5.0 安裝。
