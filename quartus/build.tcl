# build.tcl - full Quartus compile of the lqr_fpga project.
# Run from ANY directory:   quartus_sh -t build.tcl     (e.g. cd quartus; quartus_sh -t build.tcl)
# The script changes to its own directory, so relative paths in lqr_fpga.qsf resolve correctly.
set here [file dirname [file normalize [info script]]]
cd $here

load_package flow
project_open lqr_fpga

# Analysis & Synthesis, Fitter, Assembler and Timing Analyzer
execute_flow -compile

project_close

puts ""
puts "Compile finished. Reports are in: [file join $here output_files]"
puts "  lqr_fpga.map.rpt  (synthesis: embedded multiplier elements)"
puts "  lqr_fpga.fit.rpt / lqr_fpga.fit.summary  (LEs, registers, memory bits, multipliers)"
puts "  lqr_fpga.sta.rpt / lqr_fpga.sta.summary  (slack, Fmax, unconstrained paths)"
