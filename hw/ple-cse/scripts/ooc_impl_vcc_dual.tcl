# OOC synthesis + place/route for the latest PLE, four dual-read CUs, and native VCC build engine.
# Usage: vivado -mode batch -source scripts/ooc_impl_vcc_dual.tcl \
#          -tclargs <out_dir> <period_ns> <vcc_rtl_dir> [synth]
set out        [file normalize [lindex $argv 0]]
set period     [lindex $argv 1]
set vcc_rtl    [file normalize [lindex $argv 2]]
set only_synth [expr {[llength $argv] > 3 && [lindex $argv 3] eq "synth"}]
set here       [file dirname [file normalize [info script]]]
set rtl        [file normalize "$here/../rtl"]
set top        ple_cse_vcc_build_top
set tag        ${top}_dual_ncu4

file mkdir $out
set pk [list \
  "$rtl/common/ple_cse_pkg.sv" \
  "$rtl/ple/ple_pkg.sv" \
  "$rtl/ple/ple_robot_pkg.sv" \
  "$rtl/vcc/cse_vcc_pkg.sv" \
  "$rtl/cse/cse_cu_pkg.sv"]
set ple [lsearch -all -inline -not -glob [lsort [glob "$rtl/ple/*.sv"]] *_pkg.sv]
set cse [list \
  "$rtl/cse/cse_fifo.sv" \
  "$rtl/cse/cse_query_fifo.sv" \
  "$rtl/cse/cse_dispatcher.sv" \
  "$rtl/cse/cse_receiver.sv" \
  "$rtl/cse/cse_cu.sv" \
  "$rtl/cse/cse_mem_rr_arb.sv" \
  "$rtl/cse/cse_mem_rr_arb2.sv" \
  "$rtl/cse/cse_top.sv" \
  "$rtl/vcc/cse_vcc_adapter.sv" \
  "$rtl/vcc/cse_vcc_system.sv" \
  "$rtl/vcc/cse_vcc_build_system.sv"]
set vcc [list \
  "$vcc_rtl/ram_sdp.v" \
  "$vcc_rtl/stage_a.v" \
  "$vcc_rtl/build_engine.v"]

foreach f [concat $pk $ple $cse [list "$rtl/ple_cse_vcc_build_top.sv"] $vcc] {
  if {![file exists $f]} { error "missing RTL source: $f" }
}

read_verilog -sv [concat $pk $ple $cse [list "$rtl/ple_cse_vcc_build_top.sv"]]
read_verilog $vcc
synth_design -top $top -part xc7a100tcsg324-1 -mode out_of_context -flatten_hierarchy rebuilt
create_clock -name clk -period $period [get_ports clk]

proc counts {} {
  set lut  [llength [get_cells -hier -filter {PRIMITIVE_GROUP == LUT}]]
  set ff   [llength [get_cells -hier -filter {PRIMITIVE_GROUP == FLOP_LATCH}]]
  set b36  [llength [get_cells -hier -filter {REF_NAME =~ RAMB36*}]]
  set b18  [llength [get_cells -hier -filter {REF_NAME =~ RAMB18*}]]
  set lram [llength [get_cells -hier -filter {PRIMITIVE_GROUP == DMEM}]]
  set dsp  [llength [get_cells -hier -filter {REF_NAME =~ DSP*}]]
  return "lut_cells=$lut,ff=$ff,ramb36=$b36,ramb18=$b18,lutram_cells=$lram,dsp=$dsp"
}

report_utilization -file "$out/${tag}_synth_util.rpt"
report_utilization -hierarchical -hierarchical_depth 5 -file "$out/${tag}_synth_util_hier.rpt"
report_timing_summary -max_paths 10 -file "$out/${tag}_synth_timing.rpt"
write_checkpoint -force "$out/${tag}_synth.dcp"
set wns_s [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "OOCSYNTH,$tag,part=xc7a100tcsg324-1,period_ns=$period,wns_synth_ns=$wns_s,[counts]"
if {$only_synth} { exit }

if {[catch {
  opt_design
  place_design
  phys_opt_design
  route_design
} err]} {
  report_utilization -file "$out/${tag}_failed_impl_util.rpt"
  puts "OOCIMPL_FAIL,$tag,$err"
  exit 1
}

report_utilization -file "$out/${tag}_route_util.rpt"
report_utilization -hierarchical -hierarchical_depth 5 -file "$out/${tag}_route_util_hier.rpt"
report_timing_summary -max_paths 10 -file "$out/${tag}_route_timing.rpt"
report_route_status -file "$out/${tag}_route_status.rpt"
write_checkpoint -force "$out/${tag}_routed.dcp"
set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "OOCIMPL,$tag,part=xc7a100tcsg324-1,period_ns=$period,wns_synth_ns=$wns_s,wns_route_ns=$wns,whs_route_ns=$whs,[counts]"
