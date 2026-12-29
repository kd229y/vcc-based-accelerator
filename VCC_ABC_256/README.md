# VCC 點雲建圖與路徑規劃

Nexys A7-100T · 50 MHz · 4 CU · 每棵 RRT 樹 256 節點

| 版本 | 設計 | 程式碼 | FPGA 燒錄檔 |
| --- | --- | --- | --- |
| [A_SRAM_Rebuild](A_SRAM_Rebuild/) | 純 SRAM | [RTL](A_SRAM_Rebuild/rtl/) · [Host](A_SRAM_Rebuild/host/) | [vcc_sram_tree256_50mhz.bit](A_SRAM_Rebuild/vcc_sram_tree256_50mhz.bit) |
| [B_NOR_Incremental_Update](B_NOR_Incremental_Update/) | NOR 底圖與增量更新 | [RTL](B_NOR_Incremental_Update/rtl/) · [Host](B_NOR_Incremental_Update/host/) | [vcc_delta_tree256_50mhz.bit](B_NOR_Incremental_Update/vcc_delta_tree256_50mhz.bit) |
| [C_NOR_Streaming_Rebuild](C_NOR_Streaming_Rebuild/) | 串流重建至 NOR | [RTL](C_NOR_Streaming_Rebuild/rtl/) · [Host](C_NOR_Streaming_Rebuild/host/) | [vcc_stream_tree256_50mhz.bit](C_NOR_Streaming_Rebuild/vcc_stream_tree256_50mhz.bit) |

## FPGA 燒錄與重建

下載對應版本的 `.bit`，在 Vivado Hardware Manager 選取 Nexys A7-100T 的 FPGA，使用 **Program Device** 載入。三份檔案均由 Vivado 2025.1 產生，已通過繞線後時序，尚未上板驗證。B、C 用 FPGA 記憶體模擬 NOR。

若要重建，進入該版的 `rtl/` 目錄執行下列命令。輸出位於 `rtl/results/`，不會覆蓋隨附的燒錄檔。

```sh
vivado -mode batch -source fpga50.tcl
```

## 模擬與驗證

每版的 `host/` 包含對應的模擬主機程式。在已安裝 Verilator、make 和 C++ 編譯器的 Linux 或 WSL 環境，進入所選版本的目錄，執行 `python3 build_test.py` 建置含節點監測的模擬器。測試點雲另備。

[FPGA 資源與時序](https://github.com/kd229y/vcc-based-accelerator/blob/365d6649f9e4a9ae0e3f81f3aa42266266d30680/VCC_ABC_256/tree256/results/report.md) · [逐組模擬結果](https://github.com/kd229y/vcc-based-accelerator/blob/365d6649f9e4a9ae0e3f81f3aa42266266d30680/VCC_ABC_256/tree256/results/simulation/report.md)
