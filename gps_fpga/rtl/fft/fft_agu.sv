module fft_agu #(
    parameter int AW          = 5,
    parameter int L_MEM       = 3,
    parameter int L_BFU       = 5,
    parameter int L_ROM       = 1,
    parameter int HOLD_MARGIN = 1
)(
    input  logic clk,
    input  logic clr,
    input  logic start,

    // To memory
    output logic [AW-1:0] ReadGAddr,
    output logic [AW-1:0] ReadHAddr,
    output logic [AW-1:0] WriteGAddr,
    output logic [AW-1:0] WriteHAddr,

    output logic Bank0WrEN,
    output logic Bank1WriteEN,
    output logic RWAddrEN,
    output logic BankReadSelect,
    output logic LoadEnable,

    // To twiddle ROM
    output logic [AW-2:0] TwAddr,

    // Butterfly input validity
    output logic bfu_valid,

    // Status
    output logic busy,
    output logic done
);

    localparam int LW = (AW > 1) ? $clog2(AW) : 1;
    localparam int D_W = L_MEM + L_BFU;
    localparam int TW_DELAY = L_MEM - L_ROM;
    localparam int HOLD_CLKS = D_W + 1 + HOLD_MARGIN;

    // Internal signals
    logic [AW-2:0] j;
    logic [LW-1:0] level;

    logic run;
    logic rd_valid;
    logic write_valid;

    logic [AW-2:0] tw_pre;

    // Resettable butterfly-valid pipeline
    logic [L_MEM-1:0] bfu_valid_pipe;

    // ------------------------------------------------
    // AGU controller
    // ------------------------------------------------

    agu_ctrl #(
        .AW(AW),
        .HOLD_CLKS(HOLD_CLKS),
        .LW(LW)
    ) u_ctrl (
        .clk(clk),
        .clr(clr),
        .start(start),

        .j(j),
        .level(level),

        .run(run),
        .load_en(LoadEnable),
        .done(done)
    );

    // ------------------------------------------------
    // Address generation
    // ------------------------------------------------

agu_addr_gen #(.AW(AW), .LW(LW)) u_addr (
    .clk(clk), .clr(clr),
    .j(j), .level(level), .run(run),
    .ReadGAddr(ReadGAddr), .ReadHAddr(ReadHAddr),
    .tw_addr(tw_pre), .rd_valid(rd_valid)
);

    // ------------------------------------------------
    // Address and twiddle alignment
    // ------------------------------------------------

agu_write_align #(.AW(AW), .D_W(D_W), .TW_DELAY(TW_DELAY)) u_align (
    .clk(clk), .clr(clr),
    .rd_g(ReadGAddr), .rd_h(ReadHAddr),
    .tw_pre(tw_pre), .rd_valid(rd_valid),
    .WriteGAddr(WriteGAddr), .WriteHAddr(WriteHAddr),
    .TwAddr(TwAddr), .write_valid(write_valid)
);

    // ------------------------------------------------
    // Butterfly input valid alignment
    // ------------------------------------------------

    always_ff @(posedge clk) begin
        if (clr) begin
            bfu_valid_pipe <= '0;
        end else begin
            bfu_valid_pipe[0] <= rd_valid;

            for (int i = 1; i < L_MEM; i++)
                bfu_valid_pipe[i] <= bfu_valid_pipe[i-1];
        end
    end

    assign bfu_valid = bfu_valid_pipe[L_MEM-1];

    // ------------------------------------------------
    // Ping-pong bank controller
    // ------------------------------------------------

    agu_bank_ctrl u_bank (
        .level0(level[0]),
        .write_valid(write_valid),
        .done(done),

        .RWAddrEN(RWAddrEN),
        .Bank0WrEN(Bank0WrEN),
        .Bank1WriteEN(Bank1WriteEN),
        .BankReadSelect(BankReadSelect)
    );

    // ------------------------------------------------
    // Status
    // ------------------------------------------------

    assign busy = ~LoadEnable;

endmodule