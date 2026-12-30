// Brings an external clock-like pin into the clk domain.
//   * two-flop synchroniser
//   * hysteresis: the filtered level changes only after two equal samples, so ringing shorter than
//     one clk period on a jumper wire cannot produce a second edge
//   * data pins sampled together with the clock pin are delayed by the same amount: `data_o` is the
//     value the pins had at the first clk edge that saw the new clock level
// The external clock must be high and low for at least two clk periods each.
module sync_edge #(
    parameter int W = 1
)(
    input  logic         clk,
    input  logic         rst,
    input  logic         ck_i,
    input  logic [W-1:0] data_i,
    output logic         rise,
    output logic         fall,
    output logic [W-1:0] data_o
);
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    logic [2:0]   c;
    logic         f, f_d;
    logic [W-1:0] d0, d1, d2, d3;

    always_ff @(posedge clk) begin
        c  <= {c[1:0], ck_i};
        d0 <= data_i;
        d1 <= d0;
        d2 <= d1;
        d3 <= d2;
        if (rst) begin
            f   <= 1'b0;
            f_d <= 1'b0;
        end else begin
            if (c[1] == c[2]) f <= c[1];
            f_d <= f;
        end
    end

    assign rise   = f & ~f_d;
    assign fall   = ~f & f_d;
    assign data_o = d3;
endmodule
