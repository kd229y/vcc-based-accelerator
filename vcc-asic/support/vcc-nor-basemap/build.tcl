set_param general.maxThreads 4
set quad [lindex $argv 0]
set out [lindex $argv 1]
file mkdir $out
read_verilog -sv [list ple_cse_pkg.sv ple_pkg.sv ple_robot_pkg.sv cse_cu_pkg.sv]
read_verilog -sv [lsearch -all -inline -not -glob [lsort [glob ple_*.sv cse_*.sv]] *_pkg.sv]
read_verilog [list ram_sdp.v ram_sdp_split.v filter_bank_v0.v stage_a_v0.v build_engine_v0.v uart_bridge.v]
read_verilog -sv [list nor_spi.sv nor_pts_store.sv vcc_nor_uart_top.sv]
read_xdc nexys_a7_100t.xdc
read_xdc nor.xdc
synth_design -top vcc_nor_uart_top -part xc7a100tcsg324-1 -generic N_CU=4 -generic QUAD_READ=$quad -include_dirs .
report_utilization -file $out/util_synth.rpt
report_utilization -hierarchical -hierarchical_depth 5 -file $out/util_synth_hier.rpt
opt_design -directive Explore
place_design -directive Explore
phys_opt_design -directive Explore
route_design -directive Explore
report_timing_summary -file $out/timing.rpt
report_timing -max_paths 30 -nworst 1 -unique_pins -sort_by slack -delay_type max -file $out/setup_paths.rpt
report_utilization -file $out/util_impl.rpt
write_checkpoint -force $out/routed.dcp
if {[get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] < 0 ||
    [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]] < 0} {
    error "NOR variant does not meet FPGA timing; see timing.rpt"
}
write_bitstream -force $out/vcc_nor_uart_top.bit
