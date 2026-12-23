<!--
Translation Metadata:
- Source file: inspecting.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 執行時檢視

當某個東西不動時，問題幾乎總是**它有在發佈嗎？頻率對嗎？**或**發佈者明明在，為什麼
我的訂閱者什麼都收不到？**以下指令回答這兩者。每個指令都需要一個已載入
[環境](./environment.md)的終端機。

## 執行中的節點

```bash
ros2 node list
ros2 topic list
```

`ros2 node list` 也是孤兒行程檢查：停止系統後仍列出的項目，都比它的啟動器活得更久。
某個節點的發佈、訂閱與服務：

```bash
ros2 node info /localization/pose_estimator/ndt_scan_matcher
```

## 主題頻率

```bash
ros2 topic hz /sensing/lidar/concatenated/pointcloud
```

這是這裡最有用的指令：在車上多數故障是*頻率*故障，資料到得比消費端需要的更慢或更
不規則。已知正常數值：

| 主題 | 預期 |
|---|---|
| LiDAR 點雲 | 感測器的頻率：VLS128 與 Robin-W 為 10 Hz |
| `/localization/pose_estimator/pose_with_covariance` | 與 LiDAR 相同，因為 NDT 每個掃描跑一次 |
| IMU | 快得多，依來源通常是 100-400 Hz |

它也會回報間隔的離散度；平均正確但離散度大，通常指向 CPU 競爭，而不是來源太慢。

```bash
ros2 topic bw /sensing/lidar/concatenated/pointcloud   # 頻寬
ros2 topic delay /some/topic                            # header 時間戳 vs 現在
```

`ros2 topic delay` 量測帶 header 訊息的*延遲*：頻率看起來正常但資料像是過時時使用。

## 連線與 QoS

```bash
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
```

加上 `-v` 你會得到每個發佈者與訂閱者，**以及各自的 QoS 設定**，這能回答多數「主題
存在但我的節點看不到」的問題。

### QoS 不相容

先比較兩段 QoS。**RELIABLE 的訂閱者永遠不會連上 BEST_EFFORT 的發佈者**，而且沒有
錯誤訊息；LiDAR 驅動程式與 ZED 正是以 best-effort 發佈。另一個陷阱是耐久性：地圖與
`/tf_static` 是 TRANSIENT_LOCAL，所以較晚加入的 VOLATILE 訂閱者會等待一則早已送出的
訊息。見 [About QoS settings](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)；
[教學第 7 章](../tutorial/07-ros2-instrumenting-a-drive.md)會手動診斷一次。

!!! note "感測器主題請以 best-effort 發佈"

    本專案曾量測到一個以 RELIABLE 發佈的 LiDAR 驅動程式丟掉約 60 % 的點，因為可靠的
    writer 阻塞了它解析封包的執行緒。

## 訊息資料

```bash
ros2 topic echo /localization/pose_estimator/pose_with_covariance
ros2 topic echo /vehicle/status/velocity_status --once
ros2 topic echo /some/topic --field header.stamp
```

大型訊息請用 `--once`，否則點雲會灌爆終端機。如果 `echo` 什麼都沒印，它可能挑到了
不相容的 QoS：試試 `ros2 topic echo --qos-reliability best_effort <topic>`。

## 參數

```bash
ros2 param list /node_name
ros2 param get /node_name parameter_name
ros2 param set /node_name parameter_name value
```

`ros2 param get` 確認某個啟動參數到達了節點，也就是[啟動檔](./launch-files.md)
所述那條鏈的終點。

## 座標轉換

```bash
ros2 run tf2_tools view_frames        # 產生整棵 TF 樹的 PDF
ros2 run tf2_ros tf2_echo base_link map
```

缺少座標轉換常讓系統沒報錯卻產不出有用結果；`/tf_static` 在錄製 bag 時很容易漏掉。

## 診斷

Autoware 的節點在 `/diagnostics` 上發佈健康狀態，包括「活著但還沒收斂」，也就是
定位在跑與定位正常運作之間的差別：

```bash
ros2 topic echo /diagnostics
```

AutoSDV 的定位檢查：

```bash
python3 scripts/testing/localization/check_ndt_activated.py    # 已啟用，還是只是活著？
python3 scripts/testing/localization/ndt_quality_report.py     # 姿態品質
python3 scripts/testing/localization/check_imu_velocity.py     # EKF 的兩個輸入
```

## 網頁介面

以 `play_launch` 啟動的系統會提供一個網頁，列出每個節點的狀態、紀錄，以及每個行程的
CPU、記憶體與 GPU。開錯位址會什麼都看不到：

- `http://127.0.0.1:8080`：`play_launch` 預設
- `http://localhost:8081`：`just launch`，它傳了 `--web-addr 0.0.0.0:8081`

## 除錯順序

1. `ros2 node list`：節點到底有沒有在跑？
2. `ros2 topic list`：主題存在嗎？
3. `ros2 topic info -v <topic>`：發佈者與訂閱者，以及它們的 QoS
4. `ros2 topic hz <topic>`：有在送嗎？夠快嗎？
5. `ros2 topic echo <topic> --once`：內容合理嗎？
6. `ros2 param get <node> <param>`：設定有送達嗎？
7. `/diagnostics`：節點自己說它不開心嗎？

多數問題在第 3 步就有答案。

## AutoSDV 工具

- [定位診斷](../guides/localization-diagnostics.md)：上面的腳本及更多，例如掃描對
  地圖的殘差。
- [指令參考](../reference/commands.md#tool開發與監控)：`just tool tui` 監看行車，
  並且不開 RViz 就能完成初始化／設定路線／engage；`just tool plotjuggler` 把任何
  主題畫成時間曲線。
- 當車輛自己停下來時，echo `/system/fail_safe/mrm_state` 與
  `/system/operation_mode/availability`；見[最小風險操作](../guides/mrm.md)。

## 下一步

- [Autoware 管線與主題名稱](./autoware-conventions.md)
