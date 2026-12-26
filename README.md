# VCC-based Morton accelerator

以 Morton code 統一點雲濾波與碰撞結構建構，並把點雲前處理、碰撞查詢、FK 與 RRT-Connect 規劃放上晶片的整數加速器。
## 最新進度 · 2026-12-26 · 50 MHz NOR / SRAM 動態地圖版

**[架構、實驗與重跑方式](vcc-asic/README.md)** · [一般測試](vcc-asic/results/regular/summary.csv) · [方案 B 前後比較](vcc-asic/results/regular/keep_comparison.csv) · [壓力測試](vcc-asic/results/stress/frames.csv) · [Vivado 時序](vcc-asic/results/fpga/timing.rpt)

這一版在重新打包地圖時，用每個 Cell 的 1 bit 標記跳過不需保留的舊點。與相同設定下未加標記的版本相比，2,029 幀共少讀 **2,439,328 Bytes 的 NOR 資料（9.44%）**，建圖座標、規劃狀態、迭代次數和路徑點數都一致。

| 測試 | 成果 | 限制 |
|---|---|---|
| 2,029 幀一般 RTL 模擬 | 平均 5.36 ms，最慢 24.90 ms，全部在 30 ms 內回應 | 1,981 幀有可用路徑，45 幀終點碰撞，3 幀達搜尋上限 |
| 34 幀額外壓力測試 | 9 次重新寫入底圖，資料檢查全數通過 | 2 幀超時，最慢 31.12 ms |
| Nexys A7-100T 實作 | 50 MHz 繞線後時序通過，WNS +0.433 ns，WHS +0.020 ns | 已產生 bitstream，這版尚未上板量測 |

下方保留 [12/3 的 75 MHz BRAM 版本](#123-整合版)及其驗證方式。兩版使用不同的工作負載與計時範圍。原始設計見 [`spec.md`](spec.md)。

## 分工與相關 repo

| 部分 | 負責 | 位置 |
|---|---|---|
| 點雲前處理：fp32→定點、剔除、Morton 濾波（邊讀邊挑）、建表 | 本 repo | `hw/rtl/stage_a_v0.v`、`hw/rtl/build_engine_v0.v`（整合版，接 PLE-CSE）；`stage_a.v`、`build_engine.v`（獨立版） |
| RRT-Connect 規劃（PLE）、碰撞查詢（CSE）、CPU | 協作者 | [SyncMeow/PLE-CSE](https://github.com/SyncMeow/PLE-CSE) |
| 軟體功能模型（golden）與驗證系統 | 本 repo | `SoC_軟體驗證資料包/` |

> **注意**：`hw/rtl/rrt_engine.v`、`hw/rtl/query_engine.v`、`hw/rtl/fk_engine.v` 是為了在 FPGA 上做端到端驗證而寫的**參考實作**。
> 正式的規劃與碰撞查詢以 PLE-CSE 為準。

## 12/3 整合版

Nexys A7-100T、4 CU、75 MHz。兩條 Stage A 送入兩個獨立 hash bank，建表與規劃使用環境雙緩衝。每個 buffer 只存一份環境表，`CELL` 壓為 69 bits，33-bit `PTS` 按位址奇偶分到兩個雙讀埠 bank。

| 驗證 | 結果 |
|---|---|
| RTL 整合模擬 | 100 題皆符合參考模型，97 題找到路徑，3 題達迭代上限 |
| 建表與規劃重疊吞吐 | 75 MHz 換算為 1.968 ms／題 |
| Vivado 繞線後資源 | 82.5／135 BRAM、38,795 LUT、39,855 FF、157 DSP |
| 75 MHz 時序 | Setup WNS +0.415 ns，hold WHS +0.020 ns |

Verilator 5、GCC 和 Make 環境可執行 `make sim-sys-overlap`。測試固定 seed 0，從第 0 至 693 題每 7 題取一題。

在 Vivado 2025.1 產生 4 CU 的 UART bitstream。

```bash
vivado -mode batch -source hw/vivado/build_v0.tcl -tclargs 4
```

輸出位於 `hw/vivado/out_v0_ncu4/vcc_v0_uart_top.bit`。整合版的 DDR／DMA 路徑與上板吞吐待量測。

`ext/PLE-CSE` 收錄本版建置所需的 PLE／CSE RTL 和參考模型。新版 RTL 以 [`a4310ac` 的 PLE／CSE](https://github.com/kd229y/vcc-based-accelerator/tree/a4310acaa8a9cd2b152fc82d96815f6f4d78c482/hw/ple-cse) 為基礎，包含本分支的 33-bit PTS、CELL 壓縮與 PTS 奇偶分 bank 改動。

## 目錄

```
spec.md                      設計文件（方法、硬體架構、實驗計畫）
hw/
  rtl/                       Verilog-2005（Vivado / iverilog）
  tb/                        testbench（建表+查詢、FK、整顆 core 規劃、UART 端到端）
  golden/                    golden 向量產生器（直接 #include SoC_軟體驗證資料包/soc_model/core.cpp）
  vectors/                   已產生的測試向量
  sim/                       run_all.sh 等模擬腳本
  vivado/                    建置 / 燒錄腳本與 xdc（Nexys A7、Arty、Zynq）
  host/                      板上 driver 與自我測試（UART 或 Zynq MMIO）
  REPORT_meeting.md          進度報告
SoC_軟體驗證資料包/           整數功能模型、驗證 runner、獨立參考、資料
  soc_model/core.cpp         golden model（C ABI）
  upstream/vamp-vcc          git submodule：nycu-caslab/vamp-vcc @ 96a0d55（固定版本）
```

## 快速開始

```bash
git clone --recurse-submodules --branch feature/v0-4cu-pts-banked https://github.com/kd229y/vcc-based-accelerator.git
make help
make sim          # 全部 testbench（需要 iverilog >= 11）
make vectors      # 重新產生 golden 向量（需要 g++、numpy）
```

FPGA（Windows + Vivado 2025.1，Nexys A7-100T）：

```bat
cd hw\vivado
vivado -mode batch -source build_uart.tcl -tclargs nexys
vivado -mode batch -source program.tcl -tclargs out_nexys\vcc_uart_top.bit
cd ..\host
python vcc_host.py --port COM4 --bit ..\vivado\out_nexys\vcc_uart_top.bit selftest
```

## 獨立版驗證狀態

- 模擬 18 項、Nexys A7-100T 實機 selftest 全部與 `core.cpp` 逐 bit 一致：環境 SRAM 內容、每筆查詢、每顆 FK 球心、整條規劃路徑與統計。
- 100 MHz timing 通過；BRAM 82.6%、LUT 28.5%、DSP 22%。
- 效能數字、限制與下一步見 `hw/REPORT_meeting.md`。

