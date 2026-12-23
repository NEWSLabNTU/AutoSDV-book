<!--
Translation Metadata:
- Source file: docker.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# Docker 設定（已停止維護）

!!! danger "此映像檔無法建置，請勿從這裡開始。"

    **如果你想要容器，請用[桌面容器](../../running/container.md)**，那是另一個
    映像檔，已為兩種架構發佈，可以在任何筆電上執行模擬。若要安裝在主機上，請見
    [軟體安裝](./overview.md)。

    [`docker/jetson/`]([[ autosdv_src ]]/docker/jetson) 中的 Jetson Dockerfile 因兩個原因而失敗：

    1. 它的最後一步執行 `./scripts/setup-dev-env/setup-dev-env.sh -y`，該腳本
       已不存在。
    2. 它的基礎映像檔 `nvcr.io/nvidia/l4t-tensorrt:r8.6.2-devel` 屬於 JetPack 5；
       arm64 版 Autoware 1.5.0 以 JetPack 6.2.2 或更新（L4T 36.5）為目標。

該映像檔以你本機檢出的確切 commit 建立 L4T 環境。它的檔案仍在 `docker/` 下：
`Dockerfile`、`Makefile`（`build`、`run`、`run-rocker`、`save`）、
`nvidia-l4t-apt-source.list`，以及原本的 [`README.md`]([[ autosdv_src ]]/README.md)。

## 恢復步驟

1. 選擇一個 L4T 36.5 的基礎映像檔，搭配相符的 TensorRT。
2. 把已刪除的腳本改為 `./setup.sh --run --profile dev --yes`。
3. 決定是把 2-3 GB 的 Autoware Debian 下載烘進映像檔（映像檔非常龐大），還是在
   執行時取得（無法離線使用）。
4. 在容器啟動後於目標板上建置 TensorRT 引擎：它們同時綁定 TensorRT 版本**與**
   GPU，因此沒有映像檔能完全自給自足。
