// 50 MHz -> 100 MHz system clock for Cyclone V.  Same primitive and settings the Quartus PLL IP wizard
// generates, written out so the project needs no .qip file.
module sys_pll (
    input  logic refclk,
    input  logic rst,
    output logic clk_100,
    output logic locked
);
    altera_pll #(
        .fractional_vco_multiplier("false"),
        .reference_clock_frequency("50.0 MHz"),
        .operation_mode("direct"),
        .number_of_clocks(1),
        .output_clock_frequency0("100.000000 MHz"),
        .phase_shift0("0 ps"),
        .duty_cycle0(50),
        .pll_type("General"),
        .pll_subtype("General")
    ) u_pll (
        .rst(rst),
        .outclk({clk_100}),
        .locked(locked),
        .fboutclk(),
        .fbclk(1'b0),
        .refclk(refclk)
    );
endmodule
