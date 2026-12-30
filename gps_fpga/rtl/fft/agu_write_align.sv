module agu_write_align #(
    parameter int AW       = 5,
    parameter int D_W      = 8,
    parameter int TW_DELAY = 2
)(
    input logic clk,
    input logic clr,

    input logic [AW-1:0] rd_g,
    input logic [AW-1:0] rd_h,
    input logic [AW-2:0] tw_pre,
    input logic rd_valid,

    output logic [AW-1:0] WriteGAddr,
    output logic [AW-1:0] WriteHAddr,
    output logic [AW-2:0] TwAddr,
    output logic write_valid
);

    logic [AW-1:0] wg_pipe [0:D_W-1];
    logic [AW-1:0] wh_pipe [0:D_W-1];
    logic valid_pipe [0:D_W-1];

    always_ff @(posedge clk) begin
        if (clr) begin
            for (int i = 0; i < D_W; i++) begin
                wg_pipe[i] <= '0;
                wh_pipe[i] <= '0;
                valid_pipe[i] <= 1'b0;
            end
        end else begin
            wg_pipe[0] <= rd_g;
            wh_pipe[0] <= rd_h;
            valid_pipe[0] <= rd_valid;

            for (int i = 1; i < D_W; i++) begin
                wg_pipe[i] <= wg_pipe[i-1];
                wh_pipe[i] <= wh_pipe[i-1];
                valid_pipe[i] <= valid_pipe[i-1];
            end
        end
    end

    assign WriteGAddr = wg_pipe[D_W-1];
    assign WriteHAddr = wh_pipe[D_W-1];
    assign write_valid = valid_pipe[D_W-1];

    generate
        if (TW_DELAY == 0) begin : g_tw_wire
            assign TwAddr = tw_pre;
        end else begin : g_tw_delay
            logic [AW-2:0] tw_pipe [0:TW_DELAY-1];

            always_ff @(posedge clk) begin
                if (clr) begin
                    for (int i = 0; i < TW_DELAY; i++)
                        tw_pipe[i] <= '0;
                end else begin
                    tw_pipe[0] <= tw_pre;

                    for (int i = 1; i < TW_DELAY; i++)
                        tw_pipe[i] <= tw_pipe[i-1];
                end
            end

            assign TwAddr = tw_pipe[TW_DELAY-1];
        end
    endgenerate

endmodule