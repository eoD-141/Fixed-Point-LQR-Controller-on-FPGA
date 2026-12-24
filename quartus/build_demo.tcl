# build_demo.tcl - full Quartus compile of the stand-alone DE10-Lite demo.
# Run from ANY directory:   quartus_sh -t build_demo.tcl
set here [file dirname [file normalize [info script]]]
cd $here

load_package flow
project_open lqr_demo
execute_flow -compile
project_close

puts ""
puts "Compile finished. Results are in: [file join $here output_files_demo]"
puts "  lqr_demo.sof  configures the FPGA until power-off (JTAG)"
puts "  lqr_demo.pof  goes to the on-chip flash and starts at every power-up"
puts "  lqr_demo.fit.summary / lqr_demo.sta.summary  (resources / timing)"
puts "Next step: docs/bring_up.md"
