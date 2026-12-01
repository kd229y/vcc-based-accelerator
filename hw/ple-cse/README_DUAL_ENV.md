# 4-CU 雙讀埠環境記憶體實驗（2026-12-02）

分支：feat/cse-env-dual-read。基準為 feat/cse-env-rr-arb 的 b5abd82；原單讀埠實作與 2026-12-01 報告留在該分支。

## 設計

CSE 的共享模式新增 SHARED_ENV_PORTS=2。DIR、CELL、PTS 各有一個雙授權 round robin 仲裁器；每張表每個 cycle 最多選兩個不同 CU，下一個 cycle 將兩組資料送回各自的 CU。CELL 的 SC 和 BOX 在兩個埠上使用相同的 cell 位址。原本的獨立埠與共享單讀埠路徑仍可選用。

原生 VCC build_engine 新增可選的 DUAL_EXT_READ 參數，預設為 0。設為 1 時，CID、PTS、SC、BOX 使用 true dual-port RAM：建置時 port A 寫入、port B 維持建置引擎原有讀取；建置完成後兩埠均供 CSE 讀取。建置與 CSE 查詢互斥，因此不需要在寫入同時提供兩個查詢讀埠。新 RAM 定義放在 hw/rtl/ram_sdp.v，原本的 VCC core 保持 DUAL_EXT_READ=0。

## 功能驗證

- 一般 lint、原生 VCC 整合 lint、雙授權仲裁器定向測試通過。
- 共享雙埠 CSE golden trace：1,874 筆普通查詢和 3,727 筆含 kill 查詢，回應數完整且 errors=0。
- 原生 VCC 建置六個場景均 errors=0；五個成功場景各送 32 筆重疊查詢，全部收齊。
- 密集場景確實使用第二讀埠：DIR 89 次、CELL 6 次、PTS 6 次。
- 原有共享單埠 golden trace 與完整 CSE 回歸通過，包括 kill、context、worst-case、boundary 和 mutant。
- 原生 VCC 預設單埠的 hw/sim/run_all.sh 回歸：18/18 PASS、0 FAIL。

## 效能

PLE+CSE 使用相同測試參數；雙埠和單埠的查詢數有少量差異，以下比較為總週期數。

| 場景 | 獨立埠 4-CU | 共享單埠 4-CU | 共享雙埠 4-CU | 雙埠相對單埠 |
| --- | ---: | ---: | ---: | ---: |
| 階層，28 次 | 6,324,163 | 8,694,281 | 6,508,491 | -25.1% |
| 平面，6 次 | 538,123 | 743,726 | 550,339 | -26.0% |

雙埠距離獨立埠 4-CU 的週期數仍高 2.9%（階層）與 2.3%（平面）。所有場景的功能 errors=0。

## 面積與時序

Vivado OOC：xc7a100tcsg324-1，13.333 ns（75 MHz），包含 PLE、4-CU CSE、原生 VCC 建置引擎。雙埠完成 place 與 route，67,623 條可繞線網路全部繞通，routing errors=0。

| 佈線後資源 | 單埠 | 雙埠 | 裝置容量 |
| --- | ---: | ---: | ---: |
| Slice LUT | 31,755 | 32,117 | 63,400 |
| Slice | 14,593（92.07%） | 14,873（93.84%） | 15,850 |
| BRAM tile | 122.5（90.74%） | 122.5（90.74%） | 135 |
| DSP | 152 | 152 | 240 |
| Register | 35,489 | 35,509 | 126,800 |
| Setup WNS | +0.270 ns | +0.062 ns | ≥ 0 ns |
| Hold WHS | +0.040 ns | +0.027 ns | ≥ 0 ns |

雙埠新增 280 個 Slices，BRAM 沒增加。裝置尚餘 977 個 Slices 與 12.5 個 BRAM tiles。最差 setup 路徑從 PLE 的 kill 控制到 CID BRAM 位址，資料路徑約 12.621 ns，其中布線約 10.273 ns。時序餘裕很薄。

這是 out-of-context 實作，未包含其他 SoC 邏輯與板上整合；頂層輸入／輸出亦未設定 I/O delay。完整 SoC 的容量與時序需另外驗證。

## 重現方式

在 hw/ple-cse 目錄執行：

    make lint
    make lint-vcc-dual
    make test-cse-mem-rr2
    make test-cse-dual
    make test-cse-vcc-build-dual
    make test-ple-cse-dual NCU=4 ARGS="+perf=1 +directed=0 +extra=0"
    make test-cse-rr
    make test-cse

在專案根目錄執行預設 VCC 回歸：

    bash hw/sim/run_all.sh

從 hw/ple-cse 執行 OOC：

    vivado -mode batch -source scripts/ooc_impl_vcc_dual.tcl \
      -tclargs <out_dir> 13.333 ../rtl

本機報告位於 build/accel/ooc_vcc_dual_ncu4_b5abd82/，未納入 Git。功能測試使用的 Verilator 暫存 build_engine 副本僅繞過 Verilator 5.032 的內部錯誤；Vivado 使用原始 build_engine.v。
