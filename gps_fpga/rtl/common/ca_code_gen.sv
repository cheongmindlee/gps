// GPS C/A code generator: two 10-bit shift registers, no code tables.
//   load : restart at chip 0 of the PRN whose G2 start state is g2_init
//   step : advance one chip
// Both registers are reloaded at the end of every 1023-chip period, so a disturbed state heals
// itself within one millisecond.
module ca_code_gen (
    input  logic       clk,
    input  logic       load,
    input  logic       step,
    input  logic [9:0] g2_init,
    output logic       chip,      // 0 / 1 for the current index
    output logic [9:0] idx        // 0 .. 1022
);
    logic [9:0] g1, g2;

    assign chip = g1[9] ^ g2[9];

    always_ff @(posedge clk) begin
        if (load || (step && idx == 10'd1022)) begin
            g1  <= 10'h3FF;
            g2  <= g2_init;
            idx <= '0;
        end else if (step) begin
            g1  <= {g1[8:0], g1[2] ^ g1[9]};
            g2  <= {g2[8:0], g2[1] ^ g2[2] ^ g2[5] ^ g2[7] ^ g2[8] ^ g2[9]};
            idx <= idx + 1'b1;
        end
    end
endmodule
