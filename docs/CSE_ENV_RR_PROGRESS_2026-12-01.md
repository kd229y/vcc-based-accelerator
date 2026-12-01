# 2026-12-01 進度報告：4-CU 共用 VCC 環境記憶體

## 摘要

今天完成 4 個 CSE CU 共用原生 VCC 建置引擎環境記憶體的第一版，並在分支 feat/cse-env-rr-arb 提交為 abfe1ab。每張表目前每個 cycle 仲裁一筆讀取：DIR、CELL、PTS 各有獨立的 round robin 仲裁器，因此三張表可以同時各讀一筆。CELL 的 SC 與 BOX 共用位址。CU 未取得授權時會保留請求，取得授權後下一個 cycle 收到資料。

這版 PLE+CSE+建置引擎已在 xc7a100tcsg324-1 上完成 75 MHz 的 OOC 佈線；功能回歸通過。與獨立讀取埠的 4-CU 基準相比，PLE+CSE 模擬週期數增加約 37–38%，換來建置引擎與 4-CU 可同時放入目標晶片。完整 SoC 與板上驗證尚未進行。

## 今天完成的工作

1. 先前的 AABB 移到 PLE 優化已停止；今天的實作以最新 ple-cse-v2 為基礎，沒有把該優化帶入新分支。
2. 在 cse_top 加入 SHARED_ENV 參數。預設值維持獨立讀取埠；共享模式中 DIR、CELL、PTS 各用一個 round robin 仲裁器。
3. 修改 cse_cu 的請求／授權流程：DIR 等授權才取出 voxel；CELL 可在等待授權時保留 slot；PTS 只在授權後推進發送計數。
4. 接上原生 VCC build_engine 記憶體，並加上格式轉接。建置只在 CSE idle 時開始；建置占用記憶體期間停止接受查詢。
5. 加入仲裁器、共享模式 golden trace、原生 VCC 建置與重疊查詢的測試，以及 OOC 合成／佈線腳本。測試用 Verilator 5.032 需要一份等價的 build_engine 暫存副本來避開工具內部錯誤；Vivado 使用原始 RTL。

主要檔案：hw/ple-cse/rtl/cse/cse_mem_rr_arb.sv、hw/ple-cse/rtl/cse/cse_cu.sv、hw/ple-cse/rtl/vcc/cse_vcc_build_system.sv、hw/ple-cse/rtl/ple_cse_vcc_build_top.sv。重現指令見 hw/ple-cse/README_SHARED_ENV_RR.md。

## 驗證結果

| 檢查 | 結果 |
| --- | --- |
| 一般與原生 VCC lint | 通過 |
| 仲裁器定向測試 | errors=0 |
| 共享模式 golden trace | 1,874 與 3,727 筆查詢均逐筆比對通過；後者包含 kill |
| 完整 CSE 回歸 | trace、kill、context、boundary、worst-case、mutant 均通過 |
| 原生 VCC 建置 | 六個場景均 errors=0，包含失敗與空環境 |
| 重疊查詢 | 五個成功建置場景各送 32 筆，均收到 32 筆且 errors=0 |
| 獨立埠 4-CU 回歸 | 通過，週期數與原基準一致 |
| 共享埠 4-CU PLE+CSE | 階層 28 次、平面 6 次；功能 errors=0 |

PLE+CSE 效能（週期數越少越好）：

| 測試 | 獨立埠 4-CU | 共用單讀埠 4-CU | 變化 |
| --- | ---: | ---: | ---: |
| 階層，28 次 | 6,324,163 | 8,694,281 | +37.5% |
| 平面，6 次 | 538,123 | 743,726 | +38.2% |

共用單讀埠 4-CU 仍比先前獨立埠 2-CU 基準少約 9.5% 的階層週期與 13.7% 的平面週期。以上是模擬比較，兩版實際查詢數有約 0.2% 的差異；不能視為板上量測。

## 面積與時序

先前將獨立讀取記憶體與 4-CU、建置引擎合在一起時，合成需要 169.5/135 BRAM tiles，放不進目標晶片。本版共用原生記憶體後，Vivado 75 MHz OOC 完成佈線：

| 資源 | 使用量 | 容量 | 使用率 |
| --- | ---: | ---: | ---: |
| Slice LUT | 31,755 | 63,400 | 50.09% |
| Slice | 14,593 | 15,850 | 92.07% |
| BRAM tile | 122.5 | 135 | 90.74% |
| DSP | 152 | 240 | 63.33% |
| Register | 35,489 | 126,800 | 27.99% |

Setup WNS +0.270 ns，hold WHS +0.040 ns。剩餘 12.5 個 BRAM tiles 與 1,257 個 Slices；Slice 和 BRAM 是後續加入 SoC 邏輯時的主要面積限制。報告位於 build/accel/ooc_vcc_rr_ncu4_57df108/，此目錄為本機產物，未納入 Git。

## 2026-12-02 預定實驗：每張表雙讀埠

今天確認了一個值得改善的地方：7-series BRAM 可以使用 true dual port，但原生 VCC 的 ram_sdp.v 目前配置為「一個寫埠、一個讀埠」。建置完成後寫埠閒置，現有共享仲裁器仍只發出一筆讀取授權。這是目前 RTL 的限制，並非 BRAM 天生只能讀一筆。先前的參考環境記憶體 cse_env_mem 已有兩個 CU 共用 true dual-port 副本的設計；原生 build_engine 尚未套用。

明天的實驗順序：

1. 在新實驗分支保留今天的單讀埠版本作基準。將 DIR、PTS、SC、BOX 的原生記憶體改成可在建置時寫入、建置完成後雙讀的 true dual-port 介面。
2. 每張表讓仲裁器最多授權兩個 CU，對應兩組位址與下一個 cycle 的回傳對象；CELL 的 SC 與 BOX 必須兩埠同步使用相同 CU 位址。
3. 重跑功能回歸、六組建置場景與 32 筆重疊查詢測試，再用相同 PLE+CSE 場景量測週期數。
4. 重跑 Vivado 合成與佈線，確認 BRAM、Slice、75 MHz 時序是否仍符合目標。7-series RAMB36E1 的 true dual-port 單埠寬度上限為 36 bit，而 simple dual-port 可達 72 bit；PTS 為 48 bit、BOX 為 96 bit，因此 BRAM 配置可能改變，實際面積須以合成結果為準。

成功條件：功能 errors=0、OOC 可以佈線且 setup WNS 非負，並與今天的 8,694,281／743,726 cycles 基準比較改善幅度。若 BRAM 或 Slice 超量，保留今天已驗證的單讀埠版本。

今天不實作雙讀埠，明天再驗證。

## 參考資料

- 既有架構說明：docs/CSE_V2_HANDOFF.md（參考環境記憶體的 true dual-port 配置）。
- AMD UG953 RAMB36E1：https://docs.amd.com/r/2025.2-English/ug953-vivado-7series-libraries/RAMB36E1?contentId=Nm2aVbtVbH5UQNZ3PFqKqw
