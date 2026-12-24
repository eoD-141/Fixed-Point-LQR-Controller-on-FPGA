# lqr_demo.sdc - timing constraints for de10lite_demo_top (one clock: the 50 MHz board clock)
create_clock -name clk50 -period 20.000 [get_ports MAX10_CLK1_50]
derive_clock_uncertainty

# Asynchronous inputs (keys, switches, UART RX) are captured by 2-FF synchronisers.
set_false_path -from [get_ports {KEY[*] SW[*] GPIO[0]}]

# Outputs: LEDs, 7-segment displays and UART TX have no timing relation to a receiver clock.
# VGA is analogue at the connector and changes every 40 ns; its registers sit in the I/O cells
# (FAST_OUTPUT_REGISTER in the .qsf), so the bits switch together. Cut rather than given
# invented set_output_delay numbers.
set_false_path -to [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*] GPIO[*]}]
set_false_path -to [get_ports {VGA_R[*] VGA_G[*] VGA_B[*] VGA_HS VGA_VS}]
