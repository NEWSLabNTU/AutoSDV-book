<!--
Translation Metadata:
- Source file: 06-play-launch.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 6. play_launch

本書中每一條啟動指令都是 `play_launch launch`。本頁說明它是什麼、為什麼用它，以及因為**它是我們自己的軟體**，出問題時如何繞過它。

## 概觀

一個取代 `ros2 launch` 的啟動執行器，位置與參數都相同：

```bash
play_launch launch <package> <launch_file> [name:=value ...]
```

設定程式會安裝它；否則從 PyPI 安裝：

```bash
pip install play_launch
play_launch setcap      # 選用：每行程 I/O 監控、非 root 的即時排程
```

## 使用理由

- **它能正確關閉系統**，這是主要理由。殺掉 `ros2 launch` 會留下容器行程繼續執行；`play_launch` 會對整個行程群組逐級升高 SIGINT → SIGTERM → SIGKILL。
- **一個網頁介面**，預設在 `http://127.0.0.1:8080`，列出每個節點的狀態並串流其紀錄。
- **監控**：每個行程的 CPU、記憶體、I/O 與 GPU，加上 `/diagnostics`。
- **一套解析／重放流程：**

```bash
play_launch resolve <pkg> <file> args…        # 會啟動什麼，但不啟動
play_launch dump launch <pkg> <file> args…    # 寫出已解析的系統模型
play_launch up system_model.yaml              # 由該模型重複啟動
```

`resolve` 在不啟動任何東西的情況下回答「我的參數有沒有生效」。

## 與 `ros2 launch` 的關係

生態系中每個啟動檔都是對著 `ros2 launch` 撰寫與測試的。`play_launch` 由本專案維護，所以當某個啟動檔在它底下表現異常時，先問**是不是我們的問題？** 有兩個選項標示出它可能不同的地方。

### 解析器

`play_launch` 用 Rust 重新實作了啟動檔語言，並附上原本的 Python 實作作為備援：

```bash
play_launch launch <pkg> <file> --parser python
```

重新實作的版本在不尋常的檔案上可能與基準實作不一致。如果某個啟動檔解析失敗，或解析出預期外的結果，先試這個。

### 容器模式

`play_launch` 預設會覆寫可組合節點的容器化方式，以隔離行程：

```bash
play_launch launch <pkg> <file> --container-mode isolated     # 預設：每個節點 fork+exec
play_launch launch <pkg> <file> --container-mode observable   # 共用行程，ComponentEvents
play_launch launch <pkg> <file> --container-mode stock        # 完全不覆寫
```

`stock` 會使用啟動檔要求的容器。當某個可組合節點載入不了，或在 `ros2 launch` 下可以而在這裡不行時，就試它。

## 退回階梯

依序；每一步都放棄 `play_launch` 的一項行為：

```bash
play_launch launch <pkg> <file> …                        # 1. 預設
play_launch launch <pkg> <file> --parser python          # 2. 若解析有誤
play_launch launch <pkg> <file> --container-mode stock    # 3. 若可組合節點異常
ros2 launch <pkg> <file> …                                # 4. 基準；永遠可用
```

走到第 4 步時你也放棄了關閉處理，所以要殺行程群組：

```bash
kill -- -$(ps -o pgid= -p <pid> | tr -d ' ')
ros2 node list    # 確認為空
```

## 故障歸屬

> **如果它在 `ros2 launch` 下可以、在 `play_launch` 下不行，那就是 `play_launch` 的 bug。**

請回報到 [play_launch](https://github.com/NEWSLabNTU/play_launch)，而不是開成 AutoSDV 的 issue，並附上啟動檔、參數，以及階梯上讓它能動的那一階。如果兩邊都失敗，問題出在啟動檔或設定。

## 網頁介面連接埠

| 啟動方式 | 網頁介面 |
|---|---|
| `play_launch launch …` | `http://127.0.0.1:8080` |
| `just launch`、`just sim …`、`just demo run` | `http://localhost:8081` |

那些 `just` recipe 會傳 `--web-addr 0.0.0.0:8081`。開錯連接埠什麼都看不到，看起來就像系統啟動失敗。`0.0.0.0` 也讓網路上的其他機器連得到這個介面。

## 升級

`play_launch` 有過破壞性變更（例如 0.9.0 把 `replay` 改成 `up`），其中有些是改變行為而不是報錯。設定程式會安裝一個已知能與本儲存庫搭配的版本；如果你自行升級後啟動表現怪異，先懷疑升級。

## 下一步

- **[定位方法](../guides/localization-methods.md)**：`pose_source` 還能是什麼
- **[預設組態](../guides/presets.md)**：設定感知與定位
- **[在車上執行](../running/on-the-vehicle.md)**：完整的參數參考
- **[地圖](../guides/maps.md)**：為你自己的場地建一張地圖

**接下來：** [7. ROS 2 節點、主題與啟動檔](./07-ros2-instrumenting-a-drive.md)
