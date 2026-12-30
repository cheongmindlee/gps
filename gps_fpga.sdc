# 50 MHz board clock; the PLL makes the 100 MHz system clock from it
create_clock -name CLOCK_50 -period 20.000 [get_ports CLOCK_50]
derive_pll_clocks
derive_clock_uncertainty

# Every external signal is asynchronous to the system clock.  The ADC and SPI clocks are sampled by
# two-flop synchronisers (sync_edge), not used as clocks, so there is no I/O timing to close.
set_false_path -from [get_ports {KEY[*] GPIO[*]}] -to *
set_false_path -from * -to [get_ports {LEDR[*] HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]

# MISO, interrupt and tick: not synchronous to anything outside, but keep the route short.  MISO has to reach the
# ESP32 before the next rising SCLK edge.
set_max_delay -from * -to [get_ports {GPIO[28] GPIO[30] GPIO[32]}] 15.0
set_min_delay -from * -to [get_ports {GPIO[28] GPIO[30] GPIO[32]}] 0.0
