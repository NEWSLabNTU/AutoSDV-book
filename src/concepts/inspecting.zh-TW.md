<!--
Translation Metadata:
- Source file: inspecting.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 執行時檢視

當某個東西不動時，問題幾乎總是兩者之一：

1. **它有在發佈嗎？頻率對嗎？**
2. **發佈者明明在，為什麼我的訂閱者什麼都收不到？**

本頁就是回答這兩個問題的那一小組指令，也是你在 AutoSDV 上真正天天會用的。

這裡每個指令都需要一個已載入環境的終端機；參閱[環境設定](./environment.md)。

## 執行中的節點

```bash
ros2 node list
ros2 topic list
```

`ros2 node list` 也是孤兒行程檢查。停止系統後它應該是空的；任何仍列出的項目，都是
比它的啟動器活得更久的行程。

若只看某個節點發佈什麼、訂閱什麼、提供什麼：

```bash
ros2 node info /localization/pose_estimator/ndt_scan_matcher
```

## 主題頻率

```bash
ros2 topic hz /sensing/lidar/concatenated/pointcloud
```

這會持續印出量測到的頻率直到你停止它。它是這份清單中最有用的一個指令，因為在車上
多數故障是*頻率*故障而不是缺失故障：資料在，但比消費端需要的更慢或更不規則。

AutoSDV 的一些已知正常數值：

| 主題 | 預期 |
|---|---|
| LiDAR 點雲 | 感測器的頻率：VLS128 與 Robin-W 為 10 Hz |
| `/localization/pose_estimator/pose_with_covariance` | 與 LiDAR 相同，因為 NDT 每個掃描跑一次 |
| IMU | 快得多，依來源通常是 100-400 Hz |

`ros2 topic hz` 也會回報標準差與最小／最大間隔。平均正確但離散度很大的頻率，和單純
偏低的頻率是不同的問題，前者通常指向 CPU 競爭。

兩個相關指令：

```bash
ros2 topic bw /sensing/lidar/concatenated/pointcloud   # 頻寬
ros2 topic delay /some/topic                            # header 時間戳 vs 現在
```

`ros2 topic delay` 只對帶 header 的訊息有效，它量的是*延遲*。當頻率看起來正常但
系統表現得像資料過時時，那正是你要的。

## 連線與 QoS

首先，到底有沒有人連上：

```bash
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
```

`-v` 是關鍵。沒有它你只得到數量；有它你會得到每個發佈者與訂閱者，**以及各自的 QoS
設定**。那份輸出就是多數「主題存在但我的節點看不到」問題的答案。

### QoS 不相容

先比較兩段 QoS，再去看別的地方。在 AutoSDV 中會造成問題的不相容是：**RELIABLE 的
訂閱者永遠不會連上 BEST_EFFORT 的發佈者**，而且沒有錯誤訊息；LiDAR 驅動程式與 ZED
正是以 best-effort 發佈感測器資料。另一個是耐久性：地圖與 `/tf_static` 是
TRANSIENT_LOCAL，所以較晚加入的 VOLATILE 訂閱者會一直等待一則早已送出的訊息。規則
見 ROS 2 文件（[About QoS settings](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)）；
[教學第 7 章](../tutorial/07-ros2-instrumenting-a-drive.md)會手動診斷一次。

!!! note "QoS 在這裡不只是除錯問題"

    在高頻率主題上要求可靠性是有實際代價的。本專案中曾量測到一個把點雲以 RELIABLE
    發佈的 LiDAR 驅動程式丟棄了大約 60 % 的感測器點數，因為那個可靠的 writer 阻塞
    了同一條負責解析進入封包的執行緒。解法是改為 best-effort。如果你要為某個感測器
    主題選 QoS，那就是先例。

## 訊息資料

```bash
ros2 topic echo /localization/pose_estimator/pose_with_covariance
ros2 topic echo /vehicle/status/velocity_status --once
ros2 topic echo /some/topic --field header.stamp
```

`--once` 印一則就結束，那是你面對任何大型訊息時想要的。沒有它去 echo 一個點雲會
讓你的終端機每秒被灌進好幾 MB。

如果 `echo` 什麼都沒印，那就是上面的 QoS 問題：`echo` 會挑一組設定，而它可能挑到
不相容的那組。`ros2 topic echo --qos-reliability best_effort <topic>` 是快速測試。

## 參數

```bash
ros2 param list /node_name
ros2 param get /node_name parameter_name
ros2 param set /node_name parameter_name value
```

`ros2 param get` 是你確認某個啟動參數真的到達節點的方法，也就是
[啟動檔](./launch-files.md)所描述那條鏈的終點。你傳了但在這裡看不到的值，就是沒有
送達。

## 座標轉換

```bash
ros2 run tf2_tools view_frames        # 產生整棵 TF 樹的 PDF
ros2 run tf2_ros tf2_echo base_link map
```

缺少座標轉換是「系統沒報錯卻產不出有用結果」的常見成因。尤其 `/tf_static` 在錄製
bag 時很容易漏掉，而它的缺席會讓所有 frame 關係無法解析。

## 診斷

Autoware 的節點在 `/diagnostics` 上發佈健康狀態：

```bash
ros2 topic echo /diagnostics
```

它比乍看之下更有用：那是節點說出「我活著但還沒收斂」的地方，而那正是「定位在跑」
與「定位正常運作」之間的差別。

AutoSDV 為定位這個情況附了專用檢查：

```bash
python3 scripts/testing/localization/check_ndt_activated.py    # 已啟用，還是只是活著？
python3 scripts/testing/localization/ndt_quality_report.py     # 姿態品質
python3 scripts/testing/localization/check_imu_velocity.py     # EKF 的兩個輸入
```

## 網頁介面

當系統是以 `play_launch` 啟動時，會有一個網頁列出每個節點的狀態、紀錄，以及每個
行程的 CPU、記憶體與 GPU：

- `http://127.0.0.1:8080`：`play_launch` 預設
- `http://localhost:8081`：`just launch` 所用，因為它傳了
  `--web-addr 0.0.0.0:8081`

兩個都值得知道，因為開錯那個會什麼都看不到，看起來就像失敗。

## 除錯順序

當某個東西不動時，依此順序：

1. `ros2 node list`：節點到底有沒有在跑？
2. `ros2 topic list`：主題存在嗎？
3. `ros2 topic info -v <topic>`：發佈者與訂閱者，以及它們的 QoS
4. `ros2 topic hz <topic>`：有在送嗎？夠快嗎？
5. `ros2 topic echo <topic> --once`：內容合理嗎？
6. `ros2 param get <node> <param>`：設定有送達嗎？
7. `/diagnostics`：節點自己說它不開心嗎？

多數問題在第 3 步就有答案。

## AutoSDV 工具

上面所有東西都是原生的 ROS 2，在任何系統上都能用。本專案另外還備有自己的工具：

- [定位診斷](../guides/localization-diagnostics.md)：專用腳本，回答
  `ros2 topic` 回答不了的定位問題：NDT 是真的*啟用*了還是只是活著、姿態品質如何、
  掃描對地圖的殘差是多少。
- [指令參考](../reference/commands.md#tool開發與監控)：
  `just tool tui` 是行車監看與控制介面（姿態、速度、各組件狀態，以及不開 RViz
  就能完成的初始化／設定路線／engage 流程）；`just tool plotjuggler` 可以把任何
  主題畫成時間曲線。
- 當車輛自己停下來時，該 echo 的兩個主題是 `/system/fail_safe/mrm_state` 與
  `/system/operation_mode/availability`，見[最小風險操作](../guides/mrm.md)。

## 下一步

- [Autoware 管線與主題名稱](./autoware-conventions.md)：主題名稱告訴你什麼
- [環境設定](./environment.md)
