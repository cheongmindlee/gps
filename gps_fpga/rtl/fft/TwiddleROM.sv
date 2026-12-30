// Twiddle ROM, tailored from the original TwiddleROM:
//   * The sign of the sine is folded into the stored table.  The original negated the ROM output
//     in front of its register, which stops Quartus from absorbing that register into an M10K;
//     harmless at 256 entries, expensive in logic at 2048.
//   * One extra output register (total latency 2, pass L_ROM = 2 to the AGU) so the path into the
//     18x18 multipliers starts at a register.
//   * The table can be read from a hex file (TW_FILE, path relative to the Quartus project folder).
//     With TW_FILE = "" it is computed at elaboration by the original twiddle_pkg, which gives the same
//     numbers but means about 80,000 loop iterations of 64-bit division for N = 4096.
//     sim/run_tests.sh checks that file and package agree.
module TwiddleROM #(
    parameter int DATA_WIDTH = 18,
    parameter int N          = 4096,
    parameter bit FORWARD    = 1'b1,
    parameter     TW_FILE    = ""
)(
    input  logic                         clk,
    input  logic [$clog2(N)-2:0]         addr,
    output logic signed [DATA_WIDTH-1:0] W_real, W_imag
);
    localparam int DEPTH = N / 2;

    (* romstyle = "M10K" *) logic [2*DATA_WIDTH-1:0] rom [0:DEPTH-1];      // {imag, real}

    generate
        if (TW_FILE != "") begin : g_file
            initial $readmemh(TW_FILE, rom);
        end else begin : g_calc
            initial begin
                for (int k = 0; k < DEPTH; k++)
                    rom[k] = {DATA_WIDTH'(FORWARD ? -twiddle_pkg::tw_sin(k, N, DATA_WIDTH)
                                                  :  twiddle_pkg::tw_sin(k, N, DATA_WIDTH)),
                              DATA_WIDTH'(twiddle_pkg::tw_cos(k, N, DATA_WIDTH))};
            end
        end
    endgenerate

    logic [2*DATA_WIDTH-1:0] q;
    always_ff @(posedge clk) begin
        q                <= rom[addr];
        {W_imag, W_real} <= q;
    end
endmodule
