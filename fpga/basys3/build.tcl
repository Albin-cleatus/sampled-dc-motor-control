# Run from repository root, after generating pi_bist.mem with Python.
set out build/basys3
file mkdir $out
file delete -force $out/basys3_top.bit
if {![file isfile $out/pi_bist.mem]} {error "Generate the PI vector ROM first"}
set f [open $out/pi_bist.mem r]
set words [split [string trim [read $f]] "\n"]
close $f
if {[llength $words] != 4096} {error "Expected 4096 vectors"}
foreach word $words {
    if {![regexp {^[23][0-9a-fA-F]{27}$} [string trim $word]]} {
        error "Invalid 110-bit ROM data or missing valid marker"
    }
}
set_msg_config -id {Synth 8-4445} -new_severity ERROR
read_verilog {rtl/speed_pi_fixed.v fpga/basys3/basys3_top.v}
read_mem $out/pi_bist.mem
read_xdc fpga/basys3/basys3.xdc
synth_design -top basys3_top -part xc7a35tcpg236-1
opt_design
place_design
route_design
report_utilization -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt
report_drc -file $out/drc.rpt
foreach type {max min} {
    set paths [get_timing_paths -max_paths 1 -delay_type $type]
    if {[llength $paths] == 0} {error "No $type timing path"}
    set slack [get_property SLACK [lindex $paths 0]]
    if {$slack < 0} {error "Timing failed; no bitstream written ($type slack $slack)"}
}
write_bitstream -force $out/basys3_top.bit
