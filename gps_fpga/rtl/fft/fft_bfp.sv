// 2^AW-point complex FFT with block floating point.  Tailored from the 2Fast 2Fourier `fft`.
//
// Unchanged from the original: the AGU (fft_agu, agu_*), the ping-pong memory (mem_system,
// dp_ram, muxes, delay_line), bit-reversed loading, natural-order readout, the port list.
//
// Added: automatic scaling.  The original grows by AW bits and needs DW >= IN_W + AW, i.e. 22-bit
// multipliers for a 10-bit input at N = 4096.  Here every stage looks at the largest value
// the previous stage produced and shifts right by 0, 1 or 2 bits, so DW = 18 (one native Cyclone V
// multiplier) can never overflow whatever the input is.
//
//      true X[k] = (rd_re + j*rd_im) * 2^exponent           (exponent is valid while `done`)
//
// Growth bound: one butterfly output component is at most (1 + sqrt 2) = 2.414 x the largest input
// component.  With M = largest component as a fraction of full scale:
//      M < 0.375 -> shift 0 (<= 0.905)    M < 0.75 -> shift 1 (<= 0.905)    else shift 2 (<= 0.604)
//
// Inputs should be left-justified (use the top bits of IN_W) for best precision.
module fft_bfp #(
    parameter int AW          = 12,
    parameter int DW          = 18,
    parameter int HOLD_MARGIN = 2,
    parameter     TW_FILE     = ""            // see TwiddleROM
)(
    input  logic                 clk,
    input  logic                 clr,          // synchronous, active high

    input  logic                 start,
    output logic                 busy,
    output logic                 done,
    output logic [5:0]           exponent,

    // sample loading, natural order, one per clock
    input  logic                 load_valid,
    input  logic [AW-1:0]        load_addr,
    input  logic signed [DW-1:0] load_re,
    input  logic signed [DW-1:0] load_im,

    // result readout, natural order, 3-clock latency
    input  logic                 rd_en,
    input  logic [AW-1:0]        rd_addr,
    output logic                 rd_valid,
    output logic signed [DW-1:0] rd_re,
    output logic signed [DW-1:0] rd_im
);
    localparam int L_MEM = 3;
    localparam int L_BFU = 5;
    localparam int L_ROM = 2;

    function automatic logic [AW-1:0] bitrev(input logic [AW-1:0] a);
        for (int b = 0; b < AW; b++) bitrev[b] = a[AW-1-b];
    endfunction

    logic [AW-1:0] ReadGAddr, ReadHAddr, WriteGAddr, WriteHAddr, LoadDataAddr;
    logic          Bank0WrEN, Bank1WriteEN, RWAddrEN, BankReadSelect, LoadEnable;
    logic [AW-2:0] TwAddr;
    logic          bfu_valid, out_valid;

    logic        [DW-1:0] G_real, G_imag, H_real, H_imag;
    logic signed [DW-1:0] Xr, Xi, Yr, Yi, Wr, Wi;

    assign LoadDataAddr = load_valid ? bitrev(load_addr) : rd_addr;

    fft_agu #(.AW(AW), .L_MEM(L_MEM), .L_BFU(L_BFU), .L_ROM(L_ROM), .HOLD_MARGIN(HOLD_MARGIN)) u_agu (
        .clk(clk), .clr(clr), .start(start),
        .ReadGAddr(ReadGAddr), .ReadHAddr(ReadHAddr),
        .WriteGAddr(WriteGAddr), .WriteHAddr(WriteHAddr),
        .Bank0WrEN(Bank0WrEN), .Bank1WriteEN(Bank1WriteEN),
        .RWAddrEN(RWAddrEN), .BankReadSelect(BankReadSelect), .LoadEnable(LoadEnable),
        .TwAddr(TwAddr), .bfu_valid(bfu_valid), .busy(busy), .done(done));

    mem_system #(.AW(AW), .DW(DW), .OUT_REG(1'b0)) u_mem (
        .clk(clk),
        .LoadEnable(LoadEnable), .LoadDataWrite(load_valid),
        .Bank0WrEN(Bank0WrEN), .Bank1WriteEN(Bank1WriteEN),
        .RWAddrEN(RWAddrEN), .BankReadSelect(BankReadSelect),
        .Data_real_in(load_re), .Data_imag_in(load_im), .LoadDataAddr(LoadDataAddr),
        .ReadGAddr(ReadGAddr), .ReadHAddr(ReadHAddr),
        .WriteGAddr(WriteGAddr), .WriteHAddr(WriteHAddr),
        .Xr(Xr), .Xi(Xi), .Yr(Yr), .Yi(Yi),
        .G_real(G_real), .G_imag(G_imag), .H_real(H_real), .H_imag(H_imag));

    TwiddleROM #(.DATA_WIDTH(DW), .N(1 << AW), .FORWARD(1'b1), .TW_FILE(TW_FILE)) u_rom (
        .clk(clk), .addr(TwAddr), .W_real(Wr), .W_imag(Wi));

    logic [1:0] shift;

    butterfly_bfp #(.DW(DW)) u_bfu (
        .clk(clk), .rst(clr), .valid_in(bfu_valid), .shift(shift),
        .A_real(G_real), .A_imag(G_imag), .B_real(H_real), .B_imag(H_imag),
        .W_real(Wr), .W_imag(Wi),
        .X_real(Xr), .X_imag(Xi), .Y_real(Yr), .Y_imag(Yi),
        .valid_output(out_valid));

    // ---------------------------------------------------------------- block-floating-point control
    // {>= 0.75 FS, >= 0.375 FS} for one component
    function automatic logic [1:0] level(input logic signed [DW-1:0] x);
        logic [2:0] m;
        m     = x[DW-1] ? ~x[DW-2:DW-4] : x[DW-2:DW-4];
        level = {(m >= 3'b110), (m >= 3'b011)};
    endfunction

    logic [1:0] lv_q;                 // level of this clock's values
    logic [1:0] seen;                 // sticky over a stage (or over the load)
    logic       bfu_valid_d, done_d;
    logic       stage_begin;
    logic [1:0] next_shift;

    assign stage_begin = bfu_valid & ~bfu_valid_d;      // previous stage has fully drained by now
    assign next_shift  = seen[1] ? 2'd2 : (seen[0] ? 2'd1 : 2'd0);

    always_ff @(posedge clk) begin
        if (load_valid & LoadEnable)
            lv_q <= level(load_re) | level(load_im);
        else if (out_valid)
            lv_q <= level(Xr) | level(Xi) | level(Yr) | level(Yi);
        else
            lv_q <= 2'b00;

        if (clr) begin
            seen        <= 2'b00;
            shift       <= 2'd0;
            exponent    <= '0;
            bfu_valid_d <= 1'b0;
            done_d      <= 1'b0;
        end else begin
            bfu_valid_d <= bfu_valid;
            done_d      <= done;
            if (start & LoadEnable)
                exponent <= '0;
            if (stage_begin) begin
                shift    <= next_shift;
                exponent <= exponent + 6'(next_shift);
                seen     <= 2'b00;
            end else if (done & ~done_d) begin
                seen     <= 2'b00;          // last stage's flags must not leak into the next load
            end else begin
                seen     <= seen | lv_q;
            end
        end
    end

    // ---------------------------------------------------------------- readout
    logic [L_MEM-1:0] rd_pipe;
    always_ff @(posedge clk)
        if (clr) rd_pipe <= '0;
        else     rd_pipe <= {rd_pipe[L_MEM-2:0], rd_en};

    assign rd_valid = rd_pipe[L_MEM-1];
    assign rd_re    = $signed(G_real);
    assign rd_im    = $signed(G_imag);
endmodule
