<!--
Translation Metadata:
- Source file: cuda-pipeline.md
- Last synced: 2026-12-21
- Translator: Claude (Anthropic)
- Status: Complete
-->

# CUDA 點雲管線

點雲前處理可以在 GPU 上執行。三個互相獨立的參數選擇各階段的後端：

| 參數 | 預設值 | 階段 |
|--------|-----|--------------------|
| `pointcloud_backend` | `cpu` | 感測。`cuda` 會裁掉車輛自身、去畸變，並濾除環狀離群點 |
| `localization_pointcloud_backend` | `cpu` | NDT 輸入鏈：裁切盒、體素網格、隨機降採樣 |
| `pose_source` | `cuda_ndt` | 掃描匹配器 |

```bash
just launch "vehicle_id:=car_b pointcloud_backend:=cuda localization_pointcloud_backend:=cuda"
```

`pointcloud_backend:=cpu` 不做去畸變，也不做離群點濾除：它只把點雲轉換到 `base_link`。

## 支援的 LiDAR

`pointcloud_backend:=cuda` 可搭配 `robin-w`、`vlp16` 與 `vlp32c`。使用 `cube1` 時，啟動會以錯誤中止，因為 Blickfeld 驅動程式不發佈每點時間，它的點雲無法去畸變。

Robin-W 驅動程式必須以其預設的 `POINT_TYPE` 建置；參閱 [Robin-W 驅動程式](sensor-integration/lidar.md#robin-w-驅動程式)。

## 單一容器需求

每個 CUDA 階段都必須載入到同一個組件容器 `pointcloud_container` 中。`cuda_blackboard` 傳遞的是 id，而不是資料：這個 id 指向某一個行程內的裝置指標，位於另一個行程的階段會發現它背後什麼都沒有。這就是每個開關都涵蓋一整個階段的原因。

## 資料複製

兩個後端都設為 `cuda` 時，點雲仍會在主機與 GPU 之間跨越三次：

1. 在感測前處理器的輸入端複製到 GPU，因為驅動程式在 CPU 上執行
2. 在把點雲轉換到 `base_link` 的直通節點複製到主機
3. 在匹配器的輸入端複製到主機：`cuda_ndt_matcher` 是另一個行程

## 新增的濾波器

Autoware 1.5.0 沒有獨立的 CUDA 裁切盒，也沒有 CUDA 隨機降採樣。AutoSDV 在子模組 [`src/sensing/cuda_pointcloud_filters`](https://github.com/NEWSLabNTU/cuda_pointcloud_filters/tree/6a5687be711121e040096714861809b2511ec9a7) 中加入了這兩者；找不到 CUDA 工具鏈時，它會自行略過。

它們已提交到上游，即 [autoware_universe#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301)；一旦 AutoSDV 隨附的 Autoware 版本包含它們，這個子模組就會移除。修正錯誤時，請先在上游分支修正，再同步到這裡。

## 量測結果

| 開關 | 結果 |
|---|---|
| `pose_source:=cuda_ndt` | 速度是 CPU 匹配器的 1.3-1.6 倍，在 Jetson 上的 CPU 用量少 57 % |
| `localization_pointcloud_backend:=cuda` | 姿態品質與 CPU 鏈相同，10 Hz。速度未量測 |
| `pointcloud_backend:=cuda` | 未在 AutoSDV 上量測 |

完整的資料流與量測結果在 AutoSDV 儲存庫的 [`docs/design/cuda-pipeline-data-flow.md`]([[ autosdv_src ]]/docs/design/cuda-pipeline-data-flow.md) 中。
