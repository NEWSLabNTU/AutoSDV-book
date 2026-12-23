<!--
Translation Metadata:
- Source file: version-control.md
- Last synced: 2026-12-24
- Translator: Claude (Anthropic)
- Status: Complete
-->

# 版本控制

AutoSDV 儲存庫是一個**超專案**：它把子專案儲存為 _Git 子模組_，在 `.gitmodules` 中記錄各自的 URL 與一個提交雜湊值，但不儲存其檔案（[教學](https://en.wikibooks.org/wiki/Git/Submodules_and_Superprojects)）。官方 Autoware 採用不同的策略，請勿混淆。

```sh
git submodule status
```

## 含子模組的複製

以 `--recursive` 複製：

```sh
git clone --recursive https://github.com/NEWSLabNTU/AutoSDV.git
```

少了它，子模組目錄會是空的；之後可以這樣補上：

```sh
cd AutoSDV/
git submodule update --init --recursive
```

## 子模組檢視

每個子模組在 `.gitmodules` 中都有一個區段，記載其路徑與上游 URL，例如 [`src/sensor_kit/autosdv_sensor_kit_launch`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764)：

```
[submodule "src/sensor_kit/autosdv_sensor_kit_launch"]
        path = src/sensor_kit/autosdv_sensor_kit_launch
        url = https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch.git

```

對超專案而言，該路徑是一個儲存提交雜湊值的連結。雜湊值改變時，以一般的 `git add` 與 `git commit` 儲存它。

```sh
$ git submodule status src/sensor_kit/autosdv_sensor_kit_launch
 a1b2c3d4e5f6... src/sensor_kit/autosdv_sensor_kit_launch (heads/main)
```

## 子模組提交

子模組內的變更要提交兩次，並依此順序推送：

| 已提交的變更                                       | 推送至上游儲存庫                                                                                           |
|----------------------------------------------------|-----------------------------------------------------------------------------------------------------------|
| `autosdv_sensor_kit_launch` 子模組內的變更。      | [autosdv\_sensor\_kit\_launch](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch) 子專案儲存庫    |
| `autosdv_sensor_kit_launch` 子模組的新提交雜湊值。| [AutoSDV](https://github.com/NEWSLabNTU/AutoSDV) 母儲存庫                                                 |

先推送子模組：只存在於你本機檢出中的 pin 雜湊值，別人無法解析，他們的 `git submodule update` 會失敗，CI 也會跟著失敗。

```sh
# 進入子模組，並切換到要工作的分支。
cd src/sensor_kit/autosdv_sensor_kit_launch
git checkout main

# 在子模組中做一些修改。
touch a_new_file  # 建立一個檔案

# 提交並推送到上游儲存庫。
git add a_new_file
git commit -m 'Add a new file'
git push

# 回到母儲存庫
cd -

# 儲存子模組的新提交雜湊值，並推送到上游儲存庫。
git add src/sensor_kit/autosdv_sensor_kit_launch
git commit -m 'Update the autosdv_sensor_kit_launch submodule'
git push
```
