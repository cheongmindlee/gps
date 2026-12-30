// Deep simple dual-port RAM built from 2^BW banks of 2^AW words, with the bank multiplexer in its
// own pipeline stage (read latency 2) so a deep memory does not limit the clock.
module ram_banked #(
    parameter int BW = 4,
    parameter int AW = 12,
    parameter int W  = 20
)(
    input  logic             clk,
    input  logic             we,
    input  logic [BW+AW-1:0] waddr,
    input  logic [W-1:0]     wdata,
    input  logic [BW+AW-1:0] raddr,
    output logic [W-1:0]     rdata
);
    logic [W-1:0]  q [0:(1<<BW)-1];
    logic [BW-1:0] bank_q;

    genvar b;
    generate
        for (b = 0; b < (1<<BW); b = b + 1) begin : g_bank
            ram_sdp #(.AW(AW), .W(W)) u_ram (
                .clk(clk),
                .we(we && (waddr[AW +: BW] == BW'(b))),
                .waddr(waddr[AW-1:0]), .wdata(wdata),
                .raddr(raddr[AW-1:0]), .rdata(q[b]));
        end
    endgenerate

    always_ff @(posedge clk) begin
        bank_q <= raddr[AW +: BW];
        rdata  <= q[bank_q];
    end
endmodule
