// Records n_blk milliseconds of signal for the satellite search, resampled to exactly 2^AW points
// per millisecond.
//
// Why resample: the C/A code repeats every millisecond, so a circular (FFT) correlation is exact when,
// and only when, the FFT length spans a whole number of code periods.  The 6.111 report describes time
// aliasing in its FFT search and blames missing zero padding; at 4 MSPS no power-of-two FFT spans whole
// milliseconds, which causes exactly that.  With 4096 points = 1 ms no padding is needed.
//
//   mixer      shifts the IF to zero (if_inc, 2^32 = one cycle per ADC sample, signed)
//   resampler  averages the ADC samples that fall into one output point; repeats a sample when none does
//              (ADC rate below 2^AW kHz, e.g. 4.000 -> 4.096 MSPS)
//   auto scale 1/4 ms of signal sets a right shift so the stored 5-bit values are well used
//
// Works for ADC rates from 2.1 MSPS upwards.
module acq_capture #(
    parameter int FS_HZ = 4_000_000,
    parameter int AW    = 12,                  // points per ms = 2^AW
    parameter int BW    = 3                    // up to 2^BW ms
)(
    input  logic                 clk,
    input  logic                 rst,

    input  logic                 samp_valid,
    input  logic signed [gps_pkg::SW-1:0] samp_i,
    input  logic signed [gps_pkg::SW-1:0] samp_q,
    input  logic [47:0]          samp_cnt,

    input  logic                 start,        // pulse
    input  logic                 abort,
    input  logic [BW:0]          n_blk,        // 1 .. 2^BW
    input  logic [31:0]          if_inc,
    output logic                 done,         // pulse
    output logic [47:0]          first_cnt,    // ADC sample number of point 0
    output logic [2:0]           scale,        // right shift that was chosen

    output logic                 we,
    output logic [BW+AW-1:0]     waddr,
    output logic [9:0]           wdata         // {im[4:0], re[4:0]}
);
    // output points per ADC sample, 2.30 fixed point
    localparam longint      STEP_L = ((64'd1000 << AW) << 30) / FS_HZ;
    localparam logic [31:0] STEP   = 32'(STEP_L);

    // synthesis translate_off
    initial if (STEP_L >= (64'd1 << 31)) $error("acq_capture: ADC rate too low for this FFT size");
    // synthesis translate_on

    localparam int CW = 14;                    // boxcar accumulator
    localparam int LW = CW + AW;               // level sum

    typedef enum logic [1:0] {C_IDLE, C_LEVEL, C_ARM, C_RUN} state_t;
    state_t state;

    // ---------------------------------------------------------------- mixer (3 clocks)
    logic [31:0]                   if_ph;
    logic signed [3:0]             c1, s1;
    logic signed [gps_pkg::SW-1:0] i1, q1;
    logic                          v1, v2, v3;
    logic [47:0]                   n1, n2, n3;
    logic signed [7:0]             p_ic, p_qs, p_qc, p_is;
    logic signed [8:0]             mi, mq;             // valid with v3, sample number n3

    always_ff @(posedge clk) begin
        v1 <= samp_valid && (state != C_IDLE);
        v2 <= v1;
        v3 <= v2;
        n1 <= samp_cnt;
        n2 <= n1;
        n3 <= n2;
        if (rst)             if_ph <= '0;
        else if (samp_valid) if_ph <= if_ph + if_inc;

        i1 <= samp_i;
        q1 <= samp_q;
        c1 <= gps_pkg::cos32(gps_pkg::phase32(if_ph));
        s1 <= gps_pkg::sin32(gps_pkg::phase32(if_ph));

        p_ic <= i1 * c1;
        p_qs <= q1 * s1;
        p_qc <= q1 * c1;
        p_is <= i1 * s1;

        mi <= 9'(p_ic) + 9'(p_qs);
        mq <= 9'(p_qc) - 9'(p_is);
    end

    // ---------------------------------------------------------------- resampler
    logic [29:0]          frac;
    logic [31:0]          pos;
    logic                 fresh;               // next sample opens a new point
    logic signed [CW-1:0] acc_i, acc_q, sum_i, sum_q;
    logic [1:0]           emit;                // points still to be written
    logic signed [CW-1:0] out_i, out_q;

    assign pos   = {2'b00, frac} + STEP;
    assign sum_i = (fresh ? CW'(0) : acc_i) + CW'(mi);
    assign sum_q = (fresh ? CW'(0) : acc_q) + CW'(mq);

    // ---------------------------------------------------------------- 5-bit quantiser
    // rounds half away from zero: with one-bit ADC data every value may sit on a rounding boundary,
    // and rounding them all upwards would add a DC offset
    // (every operand must stay signed, otherwise >>> shifts in zeros)
    function automatic logic signed [CW-1:0] bias(input logic signed [CW-1:0] x, input logic [2:0] s);
        bias = x;
        if (s != 0) begin
            bias = x + (CW'(1) <<< (s - 3'd1));
            if (x < 0) bias = bias - CW'(1);
        end
    endfunction

    function automatic logic signed [4:0] clip(input logic signed [CW-1:0] x, input logic [2:0] s);
        logic signed [CW-1:0] r;
        r = x >>> s;
        if (r > 15)       clip =  5'sd15;
        else if (r < -15) clip = -5'sd15;
        else              clip = r[4:0];
    endfunction

    logic                 q_v, q_last;         // point between the two quantiser steps
    logic [BW+AW-1:0]     q_a;
    logic signed [CW-1:0] q_i, q_q;

    function automatic logic [CW-1:0] mag(input logic signed [CW-1:0] x);
        mag = x[CW-1] ? -x : x;
    endfunction

    logic [AW-1:0]    lvl_n;                   // level measurement over 2^(AW-2) points
    logic [LW-1:0]    lvl_sum;
    logic [CW-1:0]    lvl_mean;
    logic [BW+AW:0]   n_out, n_total;

    assign lvl_mean = CW'(lvl_sum >> (AW-2));

    always_ff @(posedge clk) begin
        q_v    <= 1'b0;
        q_last <= 1'b0;
        we     <= q_v & ~(rst | abort);
        done   <= q_last & ~(rst | abort);
        waddr  <= q_a;
        wdata  <= {clip(q_q, scale), clip(q_i, scale)};

        if (rst || abort) begin
            state     <= C_IDLE;
            emit      <= '0;
            fresh     <= 1'b1;
            frac      <= '0;
            acc_i     <= '0;
            acc_q     <= '0;
            lvl_n     <= '0;
            lvl_sum   <= '0;
            n_out     <= '0;
            n_total   <= '0;
            if (rst) begin
                scale     <= '0;
                first_cnt <= '0;
            end
        end else begin
            if (v3 && (state == C_LEVEL || state == C_RUN || state == C_ARM)) begin
                // C_ARM: this is point 0 of the recording, restart the resampler on it
                if (state == C_ARM) begin
                    first_cnt <= n3;
                    acc_i     <= CW'(mi);
                    acc_q     <= CW'(mq);
                    out_i     <= CW'(mi);
                    out_q     <= CW'(mq);
                    frac      <= STEP[29:0];
                    emit      <= STEP[31:30];
                    fresh     <= (STEP[31:30] != 0);
                    state     <= C_RUN;
                end else begin
                    acc_i <= sum_i;
                    acc_q <= sum_q;
                    out_i <= sum_i;
                    out_q <= sum_q;
                    frac  <= pos[29:0];
                    emit  <= pos[31:30];
                    fresh <= (pos[31:30] != 0);
                end
            end else if (emit != 0) begin
                emit <= emit - 1'b1;
                if (state == C_LEVEL) begin
                    lvl_sum <= lvl_sum + LW'(mag(out_i));
                    lvl_n   <= lvl_n + 1'b1;
                    if (lvl_n == (AW'(1) << (AW-2)) - 1'b1) state <= C_ARM;
                end else if (state == C_RUN) begin
                    q_v   <= 1'b1;
                    q_a   <= n_out[BW+AW-1:0];
                    q_i   <= bias(out_i, scale);
                    q_q   <= bias(out_q, scale);
                    n_out <= n_out + 1'b1;
                    if (n_out == n_total - 1'b1) begin
                        q_last <= 1'b1;
                        state  <= C_IDLE;
                        emit   <= '0;
                    end
                end
            end

            if (state == C_ARM) begin          // mean magnitude of the stored values: 3 .. 8 of 15
                if      (lvl_mean <= 14'd8)   scale <= 3'd0;
                else if (lvl_mean <= 14'd12)  scale <= 3'd1;
                else if (lvl_mean <= 14'd24)  scale <= 3'd2;
                else if (lvl_mean <= 14'd48)  scale <= 3'd3;
                else if (lvl_mean <= 14'd96)  scale <= 3'd4;
                else if (lvl_mean <= 14'd192) scale <= 3'd5;
                else                          scale <= 3'd6;
            end

            if (start) begin
                state   <= C_LEVEL;
                lvl_n   <= '0;
                lvl_sum <= '0;
                n_out   <= '0;
                n_total <= {n_blk, {AW{1'b0}}};
                fresh   <= 1'b1;
                frac    <= '0;
                emit    <= '0;
            end
        end
    end
endmodule
