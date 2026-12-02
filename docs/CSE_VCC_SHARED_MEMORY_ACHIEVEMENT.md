# 4-CU 共用 VCC 雙讀埠記憶體：實作方法與成果

- **日期：**2026-12-02
- **專案：**vcc-based-accelerator
- **版本：**feature/ple-cse-v2；RTL 完成於提交 28dfd72
- **目標：**在 Nexys A7-100T（xc7a100tcsg324-1）上，讓 PLE、4 個 CSE CU 與原生 VCC 環境建置引擎共存，並盡量保留 4-CU 的查詢效能。

## 成果摘要

原方案讓 4 個 CU 使用兩份參考環境記憶體（每兩個 CU 共用一份 true dual-port 副本），再加上建置引擎自己的記憶體。同範圍合成需要 **169.5/135 BRAM tiles（125.56%）**，無法放入目標 FPGA。

新方案直接讓 4 個 CU 使用建置引擎產生的原生 CID、SC、BOX、PTS 記憶體。每張查詢表以 round robin 每個 cycle 最多接受兩個 CU 的讀取要求。**BRAM 降至 122.5/135（90.74%），少 47 個 tiles**；包含 PLE、4-CU CSE、建置引擎的設計完成 75 MHz out-of-context（OOC）佈線，setup WNS 為 **+0.062 ns**。

在相同的 PLE+CSE 測試場景中，雙讀埠 4-CU 比共享單讀埠少約 **25–26%** 的週期；與獨立埠 4-CU 相比僅多約 **2–3%** 的週期。所有功能比對均通過。

## 原本的面積瓶頸

參考 CSE 記憶體的 4-CU 架構需要兩份環境表；原生建置引擎另外維護自己的環境表。將兩者直接並排，等於同時保留建置用記憶體與 CSE 用副本。對 xc7a100t 的合成結果如下：

| 同樣包含 PLE、4-CU CSE、建置引擎的合成 | 複製記憶體方案 | 雙讀埠共用方案 | 裝置容量 |
| --- | ---: | ---: | ---: |
| BRAM tile | 169.5（125.56%） | 122.5（90.74%） | 135 |
| Slice LUT | 57,145（90.13%） | 32,484（51.24%） | 63,400 |
| LUT as Memory | 22,426（118.03%） | 2,179（11.47%） | 19,000 |
| DSP | 152 | 152 | 240 |

複製方案的 BRAM 與 LUTRAM 都超過容量，因此沒有可比較的 place/route 面積或時序結果。**僅有 PLE+CSE、未包含建置引擎**的獨立埠 4-CU 曾使用 106 個 BRAM tiles、13,699 個 Slices；這個數字不能直接當作完整整合設計的面積。

## 做法

### 1. 重用建置引擎的兩個實體埠

在 [ram_sdp.v](../hw/rtl/ram_sdp.v) 加入 true dual-port RAM，在 [build_engine.v](../hw/rtl/build_engine.v) 加入可選的 DUAL_EXT_READ 參數，預設為 0。啟用時，CID、PTS、SC、BOX 各有兩個同步讀取埠，讀取延遲維持一個 cycle。

| 階段 | Port A | Port B |
| --- | --- | --- |
| 建置環境 | 建置引擎寫入 | 維持原本建置所需的讀取 |
| CSE 查詢 | 第二個 CU 讀取 | 第一個 CU 讀取 |

建置與查詢互斥：[cse_vcc_build_system.sv](../hw/ple-cse/rtl/vcc/cse_vcc_build_system.sv) 只在 CSE idle 時接受建置開始，建置占用記憶體時阻擋新查詢；開始建置的同一個 cycle 也先取得記憶體使用權。原有 VCC core 不啟用 DUAL_EXT_READ，維持其單讀埠行為。

### 2. 每張表獨立仲裁兩個 CU

[cse_mem_rr_arb2.sv](../hw/ple-cse/rtl/cse/cse_mem_rr_arb2.sv) 對 DIR、CELL、PTS 各選最多兩個不同 CU，輸出兩組位址與授權；下一個 cycle 依照暫存的授權對象將資料分送回 CU。[cse_top.sv](../hw/ple-cse/rtl/cse/cse_top.sv) 以 SHARED_ENV=1、SHARED_ENV_PORTS=2 選用此模式。CELL 的 SC 與 BOX 在同一埠使用相同 cell 位址。

CU 的 DIR、CELL、PTS 發送流程都以 grant 為準：沒有授權就保留請求與必要狀態，取得授權後才推進。因此記憶體反壓不會遺失 voxel、cell 或 point 讀取。共享單讀埠及原本獨立埠模式仍保留作回歸與比較。

### 3. 接線轉換，不增加查詢座標運算

[cse_vcc_adapter.sv](../hw/ple-cse/rtl/vcc/cse_vcc_adapter.sv) 對兩組讀埠各自轉換 CSE 與 VCC 的位址及資料格式：DIR 線性格位址重排為 coarse Morton key，CID 轉為 occupied/slot，SC 與 BOX 轉為 CSE cell 欄位，PTS 直接接線。這層不增加讀取 pipeline。

## 效能結果

下表為相同測試參數的 **PLE+CSE 模擬**，使用 cse_env_mem 參考環境記憶體，不包含環境建置時間；週期數越少越好。階層場景為 28 次執行（27 次求解、1 次達迭代上限），平面場景為 6 次執行（全部求解）；各版功能 errors=0。

| 場景 | 獨立埠 4-CU | 共用單讀埠 4-CU | 共用雙讀埠 4-CU | 雙埠相對單埠 | 雙埠相對獨立埠 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 階層 | 6,324,163 | 8,694,281 | 6,508,491 | 少 25.1% | 多 2.9% |
| 平面 | 538,123 | 743,726 | 550,339 | 少 26.0% | 多 2.3% |

測試使用相同場景與設定，但排程不同會造成各版接受的查詢總數略有差異；上表比較的是完整執行的總週期，不是每筆查詢的固定延遲，也不是板上量測。

## 佈線後資源與時序

Vivado 以 xc7a100tcsg324-1、13.333 ns 時脈約束執行 OOC synthesis、place、route。以下兩欄都包含 **PLE、4-CU CSE、原生建置引擎**：

| 佈線後指標 | 共用單讀埠 | 共用雙讀埠 | 裝置容量 |
| --- | ---: | ---: | ---: |
| Slice LUT | 31,755 | 32,117 | 63,400 |
| Slice | 14,593（92.07%） | 14,873（93.84%） | 15,850 |
| BRAM tile | 122.5（90.74%） | 122.5（90.74%） | 135 |
| DSP | 152 | 152 | 240 |
| Register | 35,489 | 35,509 | 126,800 |
| Setup WNS | +0.270 ns | +0.062 ns | 至少 0 ns |
| Hold WHS | +0.040 ns | +0.027 ns | 至少 0 ns |

第二個讀埠沒有增加 BRAM tiles，但增加 **280 個 Slices**，使剩餘 Slice 降至 **977/15,850**。雙埠版本的 67,623 條可繞線網路全數完成，routing errors=0。最差 setup 路徑從 PLE 的 kill 控制到 CID BRAM 位址；資料路徑約 12.621 ns，其中布線約 10.273 ns。**+0.062 ns 的 setup 餘裕很薄**，後續整合仍需注意。

## 驗證與重現

- 一般及原生 VCC 整合 lint 通過；雙授權仲裁器定向測試 errors=0。
- 共享雙埠 golden trace：1,874 筆普通查詢及 3,727 筆含 kill 查詢，回應完整且 errors=0。
- 原生 VCC 六個建置場景均 errors=0；五個成功場景各有 32 筆重疊查詢，全部收齊。
- 密集場景確認第二埠實際讀取 DIR 89 次、CELL 6 次、PTS 6 次。
- 共享單讀埠 golden trace、完整 CSE 回歸（含 kill、context、worst-case、boundary、mutant）通過；原生 VCC 預設路徑 18/18 PASS、0 FAIL。

在 hw/ple-cse 目錄執行：

    make lint lint-vcc-dual test-cse-mem-rr2
    make test-cse-dual test-cse-vcc-build-dual
    make test-ple-cse-dual NCU=4 ARGS="+perf=1 +directed=0 +extra=0"
    make test-cse-rr test-cse

在專案根目錄執行原生 VCC 預設路徑回歸：

    bash hw/sim/run_all.sh

在 hw/ple-cse 目錄執行 75 MHz OOC：

    vivado -mode batch -source scripts/ooc_impl_vcc_dual.tcl \
      -tclargs <out_dir> 13.333 ../rtl

測試使用的 Verilator 暫存 build_engine 副本只繞過 Verilator 5.032 的內部錯誤；Vivado 使用原始 RTL。本機的合成／佈線報告分別位於 build/accel/ooc_plecse_vcc_ncu4_57df108/ 與 build/accel/ooc_vcc_dual_ncu4_b5abd82/，屬於可重生產物，未納入 Git。

## 適用範圍與後續風險

這次證明 **PLE + 4-CU CSE + VCC 建置引擎**可在目標晶片完成 75 MHz OOC 佈線。OOC 不包含其他 SoC 邏輯，且頂層 I/O 沒有設定 input/output delay；尚無完整 SoC 容量、板上效能或整機時序結論。接入 SoC 時應首先檢查剩餘 Slice、BRAM 與 kill→CID 位址路徑。

相關紀錄：[單讀埠實驗](CSE_ENV_RR_PROGRESS_2026-12-01.md)、[雙讀埠測試細節](../hw/ple-cse/README_DUAL_ENV.md)。
