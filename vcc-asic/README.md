# VCC 動態地圖與路徑規劃 · 50 MHz

**2026-12-26 進度｜4 CU · 32 × 64 LRU · 單一 Seed · Cell 保留標記（方案 B）**

目標是在 30 ms 內處理一幀點雲，回報可用路徑或失敗原因，同時減少 NOR 讀取量與片上記憶體需求。一般測試中，**2,029 幀全數在時限內回應，1,981 幀有可用路徑**。另外設計的 34 幀壓力測試有 2 幀超時，最慢 31.12 ms。

[一般測試摘要](results/regular/summary.csv) · [逐幀資料](results/regular/frames.csv) · [前後比較](results/regular/keep_comparison.csv) · [壓力測試](results/stress/frames.csv) · [時序報告](results/fpga/timing.rpt)

## 地圖如何更新

```mermaid
flowchart TD
    IN["XYZ 點雲"] --> BE["點雲過濾、Voxel 化與 Morton 排序"]
    BE --> UP["動態更新與舊點保留判定"]
    UP --> META["SRAM 索引、年齡與保留標記"]
    META --> UP
    UP --> PUB["Cell Overlay 產生查詢地圖"]
    PUB -->|完整重建或 Rebase| NOR["NOR 底圖 · 最多 10,240 點"]
    PUB -->|更新有變動的 Cell| PATCH["SRAM 差異區 · 2,048 點"]
    NOR -->|歷史資料與底圖比對| UP
    PATCH -->|舊點| UP
    NOR --> CACHE["32 × 64 LRU 快取"]
    PATCH --> CACHE
    CACHE --> CSE["4 CU 環境碰撞檢查"]
    CSE <--> PLE["舊路徑重查、起終點檢查與 RRT-Connect"]
    PLE --> OUT["路徑或規劃狀態"]
```

1. **更新地圖。** 新障礙物立即納入。增量更新時，舊點周圍連續三幀都沒有觀測值才移除。第一幀或變動比例超過 25% 時完整重建。比例等於 25% 時仍走增量更新。
2. **只重讀需要的 Cell。** 初次掃描為每個 Cell 寫入 1 bit，記錄是否有舊點要保留。重新打包時，沒有保留點就用已知的 Cell 長度直接跳過。有保留點才逐點檢查。最多 1,024 個 Cell，標記共 128 Bytes。
3. **發布底圖與差異。** 每點佔 33 bits，一個 256-bit NOR 資料字放 7 點。差異區以完整 Cell 計算容量。需要 2,048 點時仍放在 SRAM，超過才將最新地圖重寫為 NOR 底圖（Rebase），並使舊快取失效。
4. **先驗證再搜尋。** 增量更新後優先重查可沿用的路徑。需要規劃時，先用原本的自碰撞與環境碰撞電路檢查起點、終點，再試直達或進入 RRT-Connect。單一 Seed，最多 3,000 次迭代。

主要陣列估算為 **307.51 KiB**，含 8.25 KiB PTS 快取和 8.25 KiB 差異區。保留完整更新地圖的 staging 版本約為 426.16 KiB。兩者差約 27.84%，其中方案 B 本身增加 0.125 KiB。計算式見 [run.py 的 sram_bits](run.py)，未計入記憶體巨集配置、周邊電路與小型 FIFO。

## 方案 B 的實測效果

對照組已啟用起終點檢查，兩組的快取、取樣設定與輸入相同。已逐幀核對建圖座標、規劃狀態、迭代數和路徑點數。這項比對未逐一驗證每個路徑關節角。

| 2,029 幀 | 加入標記前 | 方案 B | 變化 |
|---|---:|---:|---:|
| 歷史地圖讀取 | 9,988,896 B | 7,549,568 B | −24.42% |
| 全部 NOR 讀取 | 25,853,600 B | 23,414,272 B | **−9.44%** |
| 平均整幀時間 | 5.39854 ms | 5.36228 ms | −0.67% |
| 第 99 百分位 | 7.97376 ms | 7.97376 ms | 持平 |
| 最慢整幀時間 | 24.90014 ms | 24.90014 ms | 持平 |

在 1,725 次重新打包中，累計跳過 78,336 個 Cell、945,139 個歷史點。部分資料原本就放在 SRAM，所以不能把跳過點數直接換算成 NOR 讀取量。總量含查詢、歷史資料、底圖比對以及寫入後讀回驗證。尚未量測晶片功耗。

**測試組成。** 兩組變動場景、兩組連續移動與兩組事件場景各 100 幀，另外有 1,316 幀布丁盒、13 幀重複障礙物及 100 個獨立 Panda 案例。整體平均受布丁盒資料占比影響，可按[場景摘要](results/regular/summary.csv)分開比較。

**回應與成功分開計算。** 45 幀終點碰撞出現在 Moving Table 第 55–99 幀，另有 Panda 112、392、588 用完迭代上限。排除終點碰撞後，1,981 / 1,984 幀有可用路徑（99.85%）。[例外清單](results/regular/late_or_no_path.csv)列出全部 48 幀。

## 壓力測試與 30 ms 限制

34 幀刻意涵蓋差異區容量邊界、連續 Rebase、地圖滿載、障礙物阻擋及移除。地圖與功能檢查全數通過，共觸發 9 次 Rebase。12 幀依設計回報起點碰撞，22 幀有可用路徑，其中 20 幀在 30 ms 內完成。

| Panda 637 的配對情境 | 未換底圖 | 換底圖 |
|---|---:|---:|
| 移除 1 點後重新搜尋 | 25.86 ms | 26.75 ms |
| 移除 1,260 點後重新搜尋 | **30.21 ms** | **31.12 ms** |

後一組移除量剛好占 5,040 點聯集的 25%。兩個超時幀都沒有進入重新打包，方案 B 因此沒有縮短該段時間。最慢幀的更新掃描與建圖花 7.95 ms，規劃花 21.96 ms，NOR 寫入與驗證花 0.84 ms，其餘為差異處理與控制等待。這些是刻意組合的壓力條件，無法用來推算實際超時機率。

## 硬體實作

Vivado 2025.1，Nexys A7-100T，4 CU，50 MHz。繞線後 WNS **+0.433 ns**、WHS **+0.020 ns**，所有已指定時序條件通過。已產生 bitstream，這版尚未上板量測。

| 資源 | 加入標記前 | 方案 B | 使用率 |
|---|---:|---:|---:|
| LUT | 48,730 | 48,801 | 76.97% |
| FF | 50,769 | 50,788 | 40.05% |
| BRAM Tile | 100.5 | 100.5 | 74.44% |
| DSP | 169 | 169 | 70.42% |

[繞線後資源](results/fpga/util_impl.rpt) · [繞線狀態](results/fpga/route_status.rpt) · [時序](results/fpga/timing.rpt) · [對照組](results/baseline)

**計時範圍。** 報表來自 RTL 模擬，50 MHz 下 1,500,000 cycles 為 30 ms。單幀以 `frame_cycles` 為準，包含模擬器送入點資料、建圖、記憶體等待、重查與搜尋。未包含相機傳輸、主機座標轉換、實體 Flash 擦除或晶片整合成本。FPGA 以 [fpga_flash.sv](fpga_flash.sv) 模擬延遲。實際 ASIC 的 SRAM 巨集、面積與功耗仍待驗證。

## 如何核對與重跑

以下從 Git 儲存庫根目錄執行。結果和建置輸出分開存放。重跑時請使用未存在的輸出目錄。

**只看數據**可用 Python 3.10 以上版本，不需外部套件。指令會從[修改前](results/baseline/frames.csv)、[修改後](results/regular/frames.csv)和[壓力測試](results/stress/frames.csv)的逐幀紀錄重算摘要。

```bash
python3 -B vcc-asic/verify_results.py
```

**七幀 RTL 快速測試**可在 Linux 或 WSL 搭配 Verilator 5、G++、Make 執行。使用合成點雲和 FPGA 記憶體替代模型，檢查整格跳過、首尾點、座標和每幀讀取量。無須外部資料。上方的效能數據來自完整的 burst 記憶體模擬。

```bash
python3 -B vcc-asic/smoke.py
```

**重跑完整測試**另需 GCC、原始 NPY 點雲與相應的 `case.json`，以及有權使用的 `mem_array_model_burst.sv`。這些外部資料未隨儲存庫發布。目錄與案例編號列在 [config.json](results/regular/config.json)。設定變數指向本機檔案後，先跑一般測試，再用其座標輸出建立壓力情境。

```bash
export VCC_DATA=/path/to/pointcloud-updating
export VCC_BURST_MODEL=/path/to/mem_array_model_burst.sv
python3 -B vcc-asic/expanded_cache.py --published --out vcc-asic/build/replay
python3 -B vcc-asic/test_keep_cells.py --out vcc-asic/build/short
python3 -B vcc-asic/test_rebase.py --out vcc-asic/build/stress
```

一般測試會核對 108 組輸出的[座標摘要](results/regular/points_sha256.json)與方案 B 前的數據。壓力測試只要超時就會回傳退出碼 1，即使資料核對通過。請一起檢查 `status.txt`、`summary.json` 和 `frames.csv`。CSV 的 `status` 為建圖結果，`plan_status` 為規劃結果，`0` 表示成功或沿用，`1` 表示搜尋達上限，`5` 和 `6` 分別表示起點和終點碰撞。

**建立 FPGA 版本**可在 Windows 執行，必要時用 `--vivado` 指定 Vivado 執行檔。下列命令只建置，不會燒板。

```powershell
python -B vcc-asic/fpga50.py --out vcc-asic/build/fpga50
```

## 主要程式

| 模組 | 檔案 |
|---|---|
| 動態建圖、舊點保留與三幀刪除 | [vcc_dynamic_build.sv](support/vcc-dynamic-update/vcc_dynamic_build.sv) |
| 底圖與差異 Cell 對應 | [cell_overlay.sv](cell_overlay.sv) |
| 快取、NOR 存取及寫入驗證 | [asic_pts_store.sv](asic_pts_store.sv) |
| 起終點檢查 | [ple_core.sv](../ext/PLE-CSE/accel/rtl/ple/ple_core.sv)、[ple_evu.sv](../ext/PLE-CSE/accel/rtl/ple/ple_evu.sv) |
| 測試與計時 | [ycb_sim_main.cpp](support/vcc-dynamic-update/ycb_sim_main.cpp)、[expanded_cache.py](expanded_cache.py)、[test_rebase.py](test_rebase.py) |

下一步可評估共用相鄰 Cell 的末端資料字，以及加速大量舊點消失時的鄰居搜尋。這兩項尚未納入本次 RTL 或實測數據。
