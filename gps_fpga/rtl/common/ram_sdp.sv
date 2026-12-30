// Simple dual-port RAM, one clock, registered read (latency 1).
// Same behaviour as the original sdp_ram but without the zeroing `initial` loop: Quartus rejects
// loops of more than 5000 iterations, so that version cannot be made deeper than 4096.
module ram_sdp #(
    parameter int AW = 12,
    parameter int W  = 20
)(
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wdata,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  rdata
);
    (* ramstyle = "M10K, no_rw_check" *) logic [W-1:0] mem [0:(1<<AW)-1];

    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule
