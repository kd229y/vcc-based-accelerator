set_param general.maxThreads 4
file mkdir results
read_verilog -sv [list ple_cse_pkg.sv ple_pkg.sv ple_robot_pkg.sv cse_cu_pkg.sv]
read_verilog -sv [lsearch -all -inline -not -glob [lsort [glob ple_*.sv cse_*.sv]] *_pkg.sv]
read_verilog [list ram_sdp.v ram_sdp_split.v filter_bank_v0.v stage_a_v0.v build_engine_v0_selected.v uart_bridge.v]
read_verilog -sv [list fpga_flash.sv cell_overlay.sv asic_pts_store.sv vcc_dynamic_build.sv vcc_overlay_uart_top.sv]
read_xdc nexys_a7_100t.xdc
synth_design -top vcc_overlay_uart_top -part xc7a100tcsg324-1 -generic N_CU=4 -include_dirs . \
    -verilog_define VCC_FPGA -verilog_define VCC_DELTA -verilog_define VCC_ENDPOINT_CHECK -verilog_define VCC_LAST_WORD
report_utilization -file results/util_synth.rpt
report_utilization -hierarchical -hierarchical_depth 5 -file results/util_synth_hier.rpt
report_clocks -file results/clocks.rpt
set fabric [get_clocks -of_objects [get_pins u_bufg/O]]
if {[llength $fabric] != 1 || abs([get_property PERIOD $fabric] - 20.0) > 0.001} {
    error "Expected one 50 MHz fabric clock"
}
# Count physical table RAMs before all hierarchy is flattened in optimization.
set table_ram [get_cells -hier -filter {NAME =~ *u_env* && REF_NAME =~ RAMB*}]
set inventory [open results/table_ram.txt w]
foreach ram $table_ram { puts $inventory "$ram [get_property REF_NAME $ram]" }
close $inventory
opt_design -directive Explore
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
proc slack {kind} {
    set path [get_timing_paths -max_paths 1 -nworst 1 $kind]
    if {![llength $path]} {error "Missing timing paths for $kind"}
    return [get_property SLACK $path]
}
if {[slack -setup] < 0 || [slack -hold] < 0} {
    phys_opt_design -directive AggressiveExplore
}
report_route_status -file results/route_status.rpt
report_utilization -file results/util_impl.rpt
report_utilization -hierarchical -hierarchical_depth 7 -file results/util_impl_hier.rpt
report_timing_summary -report_unconstrained -file results/timing.rpt
report_timing -delay_type max -max_paths 20 -file results/setup_paths.rpt
report_timing -delay_type min -max_paths 20 -file results/hold_paths.rpt
write_checkpoint -force results/routed.dcp
set wns [slack -setup]
set whs [slack -hold]
puts "VCC 50 MHz post-route: WNS=$wns ns WHS=$whs ns"
set report [open results/timing.rpt r]
set timing [read $report]
close $report
if {$wns < 0 || $whs < 0 || ![string match "*All user specified timing constraints are met*" $timing]} {
    error "Timing failed. See results/timing.rpt"
}
write_bitstream -force results/vcc_delta_tree256_50mhz.bit
puts "VCC BITSTREAM READY"
