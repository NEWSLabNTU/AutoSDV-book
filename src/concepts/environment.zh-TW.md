<!--
Translation Metadata:
- Source file: environment.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 環境設定

終端機要先知道三樣東西裝在哪裡，才能執行 AutoSDV：ROS 2、Autoware，以及你的
AutoSDV 工作空間。每一樣都附有一個設定檔，並且疊在下面那一層之上。

![三個設定檔，以及載入它們的 .envrc](../figures/diagrams/env-stack.webp)

| 層 | 設定檔 | 加入的內容 |
|---|---|---|
| ROS 2 Humble | `/opt/ros/humble/setup.bash` | `ros2` 指令、用戶端函式庫、launch、rosbag |
| Autoware 1.5.0 | `/opt/autoware/1.5.0/setup.bash` | Autoware 的套件，以預先建置的 Debian 套件安裝（沒有 Autoware 原始碼需要編譯） |
| AutoSDV | `~/AutoSDV/install/setup.bash` | AutoSDV 自己的套件；由 `just build` 產生 |

## 手動載入

ROS 2 的慣用做法，是在每個新終端機裡自己 source 這些設定檔：

```bash
source /opt/autoware/1.5.0/setup.bash    # 也會一併 source 底下的 ROS 2
source ~/AutoSDV/install/setup.bash      # 在 `just build` 之後
```

這樣做可行，但開五個終端機就很容易漏掉其中一個，而漏了步驟的終端機不一定會明顯
失敗（見[下文](#中介軟體一致性)）。

## direnv

AutoSDV 在儲存庫根目錄附了一個 `.envrc` 檔案。
[direnv](https://direnv.net/) 會在你 `cd` 進入該資料夾時自動載入它，離開時再
卸載。只需設定一次：

1. **安裝 direnv。**

    ```bash
    sudo apt install direnv
    ```

2. **把它掛進你的 shell**，依照
   [direnv 的設定頁面](https://direnv.net/docs/hook.html)操作。使用 bash 時，把
   下面這一行加到 `~/.bashrc` 的結尾（zsh：加到 `~/.zshrc`，並改用 `zsh`；fish：在
   `~/.config/fish/config.fish` 加入 `direnv hook fish | source`）：

    ```bash
    eval "$(direnv hook bash)"
    ```

    開一個新的終端機，讓掛鉤生效。

3. **允許 AutoSDV 的 `.envrc`**，每份複製的儲存庫做一次，之後檔案有變更時再做
   一次（direnv 會提示你）：

    ```bash
    cd ~/AutoSDV
    direnv allow
    ```

從此以後，在任何終端機進入 `~/AutoSDV` 都會載入這三層，並且同時設定：

- **中介軟體**：`RMW_IMPLEMENTATION` 設為 CycloneDDS，並使用儲存庫的
  [`cyclonedds.xml`]([[ autosdv_src ]]/cyclonedds.xml)，讓 ROS 2 的流量留在這台電腦上；
- **CUDA 工具鏈**：加入 `PATH`，供 GPU 套件使用。

第一次 `just build` 之後，direnv 會注意到新的 `install/setup.bash` 並自行重新
載入。`just` recipe 會自己 source 同樣的這幾層，所以在該資料夾裡的任何終端機都能
使用。

!!! tip "不使用 direnv"
    在儲存庫根目錄執行 `source .envrc`，就是手動做同一件事；它會對 `PATH_add` 與
    `watch_file` 那幾行印出警告，因為只有 direnv 看得懂它們。每個終端機都要做
    一次。

## 中介軟體一致性

ROS 2 程式必須使用**相同的中介軟體**才能找到彼此。跳過 `.envrc` 的終端機可能會退回
ROS 2 預設的中介軟體，於是完全看不到執行中的堆疊：`ros2 topic list` 是空的或不
完整，`ros2 bag record` 錄出空的 bag，而且沒有任何東西回報錯誤。當兩個終端機的
結果不一致時，請檢查：

```bash
echo $RMW_IMPLEMENTATION      # 每個終端機都應為 rmw_cyclonedds_cpp
```

要改用另一套中介軟體，請以資料夾為單位選擇，讓每個終端機都跟著改：

```bash
RMW_IMPLEMENTATION=rmw_zenoh_cpp direnv reload
```

## 缺少的層

| 症狀 | 缺少 | 解法 |
|---|---|---|
| `ros2: command not found` | 全部 | `cd ~/AutoSDV`（direnv），或 source 上面的檔案 |
| `Package 'autosdv_launch' not found` | 工作空間 | `just build`，然後重新進入該資料夾 |
| 錯誤訊息提到某個 Autoware 套件 | Autoware | 檢查 `/opt/autoware/1.5.0` 是否存在：[推薦安裝方式](../getting-started/installation/recommended.md) |
| `direnv: error .envrc is blocked` | 許可 | `direnv allow` |
| 在某個終端機可以，在另一個不行 | 那個終端機的環境 | 比較 `echo $RMW_IMPLEMENTATION`；在 `~/AutoSDV` 裡開啟它 |

## 延伸閱讀

- [手動環境設定](../getting-started/installation/manual-environment.md)：
  手動安裝各層、其他中介軟體、overlay。
- [ROS 2：Configuring the environment](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Configuring-ROS2-Environment.html)
  與 [Using colcon](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)：
  設定檔與 overlay 的一般概念。
- 下一頁：[啟動檔](launch-files.md)，一道指令如何啟動整個堆疊。
