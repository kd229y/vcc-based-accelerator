# VCC 點雲建圖與路徑規劃｜A、B、C 程式導讀

雙擊 **index.html** 可離線瀏覽程式、行號與差異。原始碼保留實驗目錄名稱。三版均採單緩衝、4 個碰撞檢測單元、50 MHz，RRT-Connect 起點樹和終點樹各 256 節點。請分別編譯，三套 RTL 有同名模組。

|版本與路徑|FPGA 頂層|閱讀重點|
|---|---|---|
|A · tree256/sram/rtl|vcc_rebuild_uart_top.sv|sram_pts_store.sv 直接儲存最多 10,240 個 33 bit 代表點，容量 41.25 KiB。|
|B · tree256/delta/rtl|vcc_overlay_uart_top.sv|vcc_dynamic_build.sv 合併歷史觀測，cell_overlay.sv 管理整格差異。NOR 保存底圖，SRAM 差異區最多 2,048 點。|
|C · tree256/stream/rtl|vcc_rebuild_uart_top.sv|build_engine_v0_selected.v 依 Morton 順序從雜湊表取點，asic_pts_store.sv 分批比對與寫入 NOR。|

## 沿著一幀資料讀程式

1. 模擬主機先將整幀 XYZ 讀進 payload。A、B 共用 host/single.cpp，C 使用 stream/host/single.cpp。需要重建時，每次 pt2_valid 與 pt2_ready 同時成立就送出最多兩點。主機的整幀緩衝不計入片上 SRAM。
2. 打開 stage_a_v0.v 和 filter_bank_v0.v 看量化與篩選。完成篩選時，片上雜湊表仍保存全部代表點。兩個 bank 各 6,144 槽，每槽 49 bit，共 73.5 KiB，未計遮罩與索引。
3. 在 C 的 build_engine_v0_selected.v 第 479–490 行追蹤 SC_HASH、SC_TEST、SC_SEND。查到代表點後，等 pts_ready 才送出。每個 256 bit 字裝 7 點，每批最多 16 字，即 112 點、512 B。C 省下完整 PTS 暫存陣列，仍需雜湊表和查詢快取。
4. 在 ple_core.sv、ple_tree.sv 看搜尋和樹節點，再從 cse_top_nor.sv、cse_cu_nor.sv 看碰撞查詢。規劃使用 HDR、DIR、CELL 和 PTS，無須回查建圖雜湊表。B、C 的 PTS 快取各為 8.25 KiB。三版目前都沒有讓搜尋樹與雜湊表共用實體 SRAM。

## 如何建置

在已設定 Vivado 2025.1 的命令列，進入任一版的 rtl 目錄執行以下命令。Tcl 已列出該版檔案、巨集、XDC 和頂層。目標板為 Nexys A7-100T，輸出位於該版 rtl/results。

    vivado -mode batch -source fpga50.tcl

如需建置 Verilator 模擬器，在 Linux 或 WSL 安裝 Python 3、Verilator、make 和 C++ 編譯器後，從解壓縮根目錄執行以下命令。

    python3 tree256/build_test.py sram delta stream

腳本在暫存副本加上節點用量監測，呼叫 compile.py，輸出 tree256/results/simulation/各版本/sim。模擬頂層為 ycb_sim_top.sv，C++ 入口為 single.cpp。A 目錄內的 ycb_sim_main.cpp 未納入此建置。模擬器需要二進位輸入，本包未附原始資料集、回放環境、bitstream 或工具產物。

## 驗證紀錄

[FPGA 資源及時序](tree256/results/report.md) · [模擬結果](tree256/results/simulation/report.md) · [逐幀紀錄](tree256/results/simulation/frames.csv)

802 幀包含自主移動 675 幀、壓力測試 27 幀及靜態 100 案。固定路徑回放另計。A、C 各成功 707 幀，B 成功 699 幀。B 在壓力組多出 8 幀起點碰撞，增量版會保留歷史觀測，三版可能查到不同地圖。

數據取自既有測試。時間以 RTL 週期換算，未含主機前處理及 UART。FPGA 用記憶體模型代替 NOR，BRAM 數包含該模型。尚未上板驗證實體 Flash。SHA256.txt 可核對封裝檔案。
