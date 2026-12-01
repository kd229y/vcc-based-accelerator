# Board build of the external hash49 design (zip 1119) behind vcc_zip_top (UART), Nexys A7-100T, 75 MHz.
# Same file set as the zip's check_arty.tcl hash49 option: upstream PLE-CSE 7733701 minus ple_top / cse_env_mem,
# plus the zip's ram_sdp, stage_a, hash49/build_engine, cse_env_mem_tdp, ple_top_interlocked, ple_cse_interlocked,
# cse_build_loader, ple_cse_build_top.   Layout: up/ (upstream accel/rtl), loc/ (zip rtl), ours/ (wrapper, xdc).
set here [file dirname [file normalize [info script]]]
set up   $here/up
set loc  $here/loc
set out  $here/out
file mkdir $out
read_verilog -sv [list $up/common/ple_cse_pkg.sv $up/ple/ple_pkg.sv $up/ple/ple_robot_pkg.sv $up/cse/cse_cu_pkg.sv]
set ple [lsearch -all -inline -not -glob [lsort [glob $up/ple/*.sv]] *_pkg.sv]
set ple [lsearch -all -inline -not -glob $ple */ple_top.sv]
set cse [lsearch -all -inline -not -glob [lsort [glob $up/cse/*.sv]] *_pkg.sv]
set cse [lsearch -all -inline -not -glob $cse */cse_env_mem.sv]
read_verilog -sv [concat $ple $cse]
read_verilog [list $loc/ram_sdp.v $loc/stage_a.v $loc/hash49/build_engine.v $here/ours/uart_bridge.v]
read_verilog -sv [list $loc/cse_env_mem_tdp.sv $loc/ple_top_interlocked.sv $loc/ple_cse_interlocked.sv \
                       $loc/cse_build_loader.sv $loc/ple_cse_build_top.sv $here/ours/vcc_zip_top.sv]
read_xdc $here/ours/nexys_a7_100t.xdc
synth_design -top vcc_zip_top -part xc7a100tcsg324-1 -include_dirs $up/common -max_bram 260   ;# same limit as the zip's check_arty.tcl
opt_design -directive Explore
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
if {[get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] < 0} { phys_opt_design -directive AggressiveExplore }
report_utilization -file $out/util_impl.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $out/util_impl_hier.rpt
report_timing_summary -file $out/timing.rpt
write_bitstream -force $out/vcc_zip_top.bit
puts "Bitstream: $out/vcc_zip_top.bit"
