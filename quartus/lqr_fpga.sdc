# lqr_fpga.sdc - timing constraints for de10lite_top (50 MHz board clock)
create_clock -name clk50 -period 20.000 [get_ports MAX10_CLK1_50]
derive_clock_uncertainty

# Asynchronous inputs: KEY[0] (reset), SW[2:0] (display select) and GPIO[0] (UART RX) are all
# captured by 2-FF synchronisers in de10lite_top, so no timing relation to clk50 is required.
# KEY[1] and SW[9:3] are unused. GPIO[0] is the only GPIO bit used as an input.
set_false_path -from [get_ports {KEY[*] SW[*] GPIO[0]}]

# Outputs: LEDs, 7-segment displays and UART TX (GPIO[1]) drive human-scale or asynchronous
# (115200 baud) loads with no source-synchronous timing requirement, so they are cut from
# timing rather than given invented set_output_delay numbers. The other GPIO bits are high-Z.
set_false_path -to [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*] GPIO[*]}]
