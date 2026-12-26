set serial [lindex $argv 0]
if {![regexp {^[[:alnum:]]+$} $serial]} {error "Missing Digilent serial"}
open_hw_manager
connect_hw_server
set target [get_hw_targets -quiet */Digilent/$serial]
if {[llength $target] != 1} {error "Nexys A7 target not found"}
current_hw_target $target
open_hw_target
set device [get_hw_devices -quiet -filter {NAME =~ xc7a100t_*}]
if {[llength $device] != 1} {error "Expected one XC7A100T"}
current_hw_device $device
set_property PROGRAM.FILE [file normalize results/vcc_overlay_50mhz.bit] $device
program_hw_devices $device
refresh_hw_device $device
if {[get_property REGISTER.IR.BIT5_DONE $device] != 1} {error "DONE pin not high"}
close_hw_target
close_hw_manager
