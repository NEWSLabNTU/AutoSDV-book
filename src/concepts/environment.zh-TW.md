<!--
Translation Metadata:
- Source file: environment.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 環境設定

終端機要先 source 三個設定檔才能執行 AutoSDV，每一個都疊在下面那一層之上。

![三個設定檔，以及載入它們的 .envrc](../figures/diagrams/env-stack.webp)

| 層 | 設定檔 | 加入的內容 |
|---|---|---|
| ROS 2 Humble | `/opt/ros/humble/setup.bash` | `ros2` 指令、用戶端函式庫、launch、rosbag |
| Autoware 1.5.0 | `/opt/autoware/1.5.0/setup.bash` | Autoware 的套件，預先建置的 Debian 套件 |
| AutoSDV | `~/AutoSDV/install/setup.bash` | AutoSDV 自己的套件；由 `just build` 產生 |

## 手動載入

ROS 2 的慣用做法，在每個新終端機裡：

```bash
source /opt/autoware/1.5.0/setup.bash    # 也會一併 source 底下的 ROS 2
source ~/AutoSDV/install/setup.bash      # 在 `just build` 之後
```

開五個終端機就很容易漏掉一個，而那個終端機不一定會明顯失敗
（見[下文](#中介軟體一致性)）。

## direnv

[direnv](https://direnv.net/) 會在你 `cd` 進入該資料夾時載入儲存庫的 `.envrc`，
離開時再卸載。只需設定一次：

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

從此以後，進入 `~/AutoSDV` 都會載入這三層，並且同時設定：

- **中介軟體**：`RMW_IMPLEMENTATION` 設為 CycloneDDS，並使用儲存庫的
  [`cyclonedds.xml`]([[ autosdv_src ]]/cyclonedds.xml)，讓 ROS 2 的流量留在這台電腦上；
- **CUDA 工具鏈**：加入 `PATH`，供 GPU 套件使用。

第一次 `just build` 之後，direnv 會自行重新載入。`just` recipe 會自己 source
同樣的這幾層。

!!! tip "不使用 direnv"
    在每個終端機的儲存庫根目錄執行 `source .envrc`；忽略它對 `PATH_add` 與
    `watch_file` 的警告，只有 direnv 看得懂那兩行。

## 中介軟體一致性

ROS 2 程式必須透過**相同的中介軟體**才能找到彼此。跳過 `.envrc` 的終端機可能會退回
預設值，默默地看不到執行中的堆疊：`ros2 topic list` 是空的或不完整，
`ros2 bag record` 錄出空的 bag。當兩個終端機的結果不一致時，請檢查：

```bash
echo $RMW_IMPLEMENTATION      # 每個終端機都應為 rmw_cyclonedds_cpp
```

要更換中介軟體，請以資料夾為單位更換，讓每個終端機都跟著改：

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
  手動安裝各層、其他中介軟體。
- ROS 2：[Configuring the environment](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Configuring-ROS2-Environment.html)
  與 [Using colcon](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)。
- 下一頁：[啟動檔](launch-files.md)。
