// ADC input: oversampled clock capture, format conversion, optional DC removal and digital gain,
// sample numbering and health monitoring.  Output samples are 4-bit signed (-7..+7).
//
//   ADC_W = 1       sign bit only                         -> +-1
//   ADC_W = 2, 3    coarse ADC (e.g. MAX2769)             -> odd levels +-1, +-3, ...
//   ADC_W >= 4      multi-bit ADC                         -> DC removal + automatic gain -> 4 bits
//
//   ADC_FMT: 0 = two's complement   1 = sign-magnitude (MSB = sign)   2 = offset binary
//   IQ     : 1 = complex samples    0 = real samples at a low IF (Q input ignored)
//
// The ADC clock is sampled by clk, not used as a clock: no dedicated clock pin and no clock-domain
// crossing FIFO are needed.  It must be slower than clk/5 (20 MHz at clk = 100 MHz).
// All receiver timing counts ADC samples, so the FPGA board oscillator does not affect the
// position solution; the RF front end's reference oscillator is the only time base that matters.
module adc_frontend #(
    parameter int ADC_W   = 1,
    parameter int ADC_FMT = 0,
    parameter bit IQ      = 1'b1,
    parameter int CLK_HZ  = 100_000_000
)(
    input  logic                 clk,
    input  logic                 rst,

    input  logic                 adc_clk,
    input  logic [ADC_W-1:0]     adc_i,
    input  logic [ADC_W-1:0]     adc_q,

    input  logic                 cfg_fall_edge,     // sample data on the falling ADC clock edge
    input  logic                 cfg_conj,          // negate Q (high-side LO mixing inverts the spectrum)
    input  logic                 cfg_dc_en,         // ADC_W >= 4: remove DC offset
    input  logic                 cfg_agc_hold,      // ADC_W >= 4: freeze the digital gain

    output logic                 samp_valid,
    output logic signed [gps_pkg::SW-1:0] samp_i,
    output logic signed [gps_pkg::SW-1:0] samp_q,
    output logic [47:0]          samp_cnt,          // number of the sample now on samp_i/q

    output logic [19:0]          level,             // sum of |i|+|q| over the last 4096 samples
    output logic [17:0]          gain,              // digital gain, 2^14 = 1.0 (ADC_W >= 4)
    output logic [31:0]          rate,              // ADC samples counted in the last 10 ms
    output logic                 adc_missing        // no ADC clock edge for 100 us
);
    logic                 rise, fall, take;
    logic [2*ADC_W-1:0]   raw;

    sync_edge #(.W(2*ADC_W)) u_sync (
        .clk(clk), .rst(rst), .ck_i(adc_clk), .data_i({adc_q, adc_i}),
        .rise(rise), .fall(fall), .data_o(raw));

    assign take = cfg_fall_edge ? fall : rise;

    // ---------------------------------------------------------------- number format
    function automatic logic signed [ADC_W-1:0] to_twos(input logic [ADC_W-1:0] x);
        logic [ADC_W-1:0] m;
        m = x;
        m[ADC_W-1] = 1'b0;                                 // magnitude part
        if (ADC_FMT == 2)
            to_twos = x ^ (ADC_W'(1) << (ADC_W-1));
        else if (ADC_FMT == 1 && ADC_W > 3)
            to_twos = x[ADC_W-1] ? -m : m;
        else if (ADC_FMT == 1 && ADC_W > 1)
            to_twos = x[ADC_W-1] ? ~m : m;                 // so that 2x+1 below gives +-(2m+1)
        else
            to_twos = x;
    endfunction

    logic                    v1;
    logic signed [ADC_W-1:0] i1, q1;
    always_ff @(posedge clk) begin
        v1 <= take & ~rst;
        if (take) begin
            i1 <= to_twos(raw[0 +: ADC_W]);
            q1 <= to_twos(raw[ADC_W +: ADC_W]);
        end
    end

    // ---------------------------------------------------------------- to 4-bit samples
    localparam int XW = ADC_W + 1;                             // sample after DC removal
    localparam int PW = XW + 19;                               // ... times the 18-bit gain
    localparam int DCW = ADC_W + 16;                           // DC accumulators

    logic                         v2;
    logic signed [gps_pkg::SW-1:0] i2, q2;
    logic                         win_new;                     // `level` has just been updated

    function automatic logic signed [3:0] requant(input logic signed [PW-1:0] p);
        logic signed [PW-1:0] r;
        r = (p + PW'(8192)) >>> 14;
        if (r > 7)       requant =  4'sd7;
        else if (r < -7) requant = -4'sd7;
        else             requant = r[3:0];
    endfunction

    generate
        if (ADC_W <= 3) begin : g_direct
            logic signed [3:0] ix, qx;
            assign ix = 4'(i1);
            assign qx = 4'(q1);
            always_ff @(posedge clk) begin
                v2 <= v1 & ~rst;
                i2 <= (ix <<< 1) | 4'sd1;                      // mid-rise: 2x+1
                q2 <= IQ ? ((qx <<< 1) | 4'sd1) : 4'sd0;
            end
            assign gain = 18'd16384;
        end else begin : g_agc
            // DC estimate: first-order leak, time constant 2^14 samples
            logic signed [DCW-1:0] dc_i, dc_q;
            logic signed [XW-1:0]  xi, xq;
            logic                  va, vb;
            logic signed [PW-1:0]  mi, mq;
            logic [17:0]           g;

            always_ff @(posedge clk) begin
                if (rst) begin
                    dc_i <= '0;  dc_q <= '0;
                    va <= 1'b0;  vb <= 1'b0;  v2 <= 1'b0;
                    g  <= 18'd16384;
                end else begin
                    va <= v1;  vb <= va;  v2 <= vb;
                    if (v1) begin
                        dc_i <= dc_i + DCW'(i1) - DCW'(dc_i >>> 14);
                        dc_q <= dc_q + DCW'(q1) - DCW'(dc_q >>> 14);
                    end
                    // target: mean |i| = mean |q| = 2.4 LSB, i.e. sigma = 3 LSB of a 4-bit quantiser
                    // (0.05 dB loss).  Steps of 1/16 once per window, dead band +-1/8.
                    if (win_new && !cfg_agc_hold) begin
                        if (level > (IQ ? 20'd22118 : 20'd11059)) begin
                            if (g > 18'd32) g <= g - (g >> 4);
                        end else if (level < (IQ ? 20'd17203 : 20'd8602)) begin
                            if (g < 18'd240000) g <= g + (g >> 4) + 18'd1;
                        end
                    end
                end
                xi <= XW'(i1) - (cfg_dc_en ? XW'(dc_i >>> 14) : XW'(0));
                xq <= XW'(q1) - (cfg_dc_en ? XW'(dc_q >>> 14) : XW'(0));
                mi <= xi * $signed({1'b0, g});
                mq <= xq * $signed({1'b0, g});
                i2 <= requant(mi);
                q2 <= IQ ? requant(mq) : 4'sd0;
            end
            assign gain = g;
        end
    endgenerate

    // ---------------------------------------------------------------- level statistics
    function automatic logic [3:0] mag(input logic signed [gps_pkg::SW-1:0] x);
        mag = x[gps_pkg::SW-1] ? 4'(-x) : 4'(x);
    endfunction

    logic [11:0] win_cnt;
    logic [19:0] win_acc, win_sum;
    logic [4:0]  win_add;
    logic        win_end;                                      // last sample of a 4096-sample window
    assign win_add = {1'b0, mag(i2)} + {1'b0, mag(q2)};
    assign win_sum = win_acc + 20'(win_add);
    assign win_end = v2 && (win_cnt == 12'hFFF);

    always_ff @(posedge clk) begin
        win_new <= win_end & ~rst;
        if (rst) begin
            win_cnt <= '0;
            win_acc <= '0;
            level   <= '0;
        end else if (v2) begin
            win_cnt <= win_cnt + 1'b1;
            win_acc <= win_end ? '0 : win_sum;
            if (win_end) level <= win_sum;
        end
    end

    // ---------------------------------------------------------------- output and numbering
    logic [47:0] next_cnt;
    always_ff @(posedge clk) begin
        samp_valid <= v2 & ~rst;
        if (rst) begin
            next_cnt <= '0;
            samp_cnt <= '0;
        end else if (v2) begin
            next_cnt <= next_cnt + 1'b1;
            samp_cnt <= next_cnt;
        end
        if (v2) begin
            samp_i <= i2;
            samp_q <= cfg_conj ? -q2 : q2;
        end
    end

    // ---------------------------------------------------------------- ADC clock health
    localparam int GATE    = CLK_HZ / 100;        // 10 ms
    localparam int TIMEOUT = CLK_HZ / 10_000;     // 100 us
    localparam int GW      = $clog2(GATE+1);
    localparam int TW      = $clog2(TIMEOUT+1);
    logic [GW-1:0] gate_cnt;
    logic [TW-1:0] idle_cnt;
    logic [31:0]   rate_cnt;

    always_ff @(posedge clk) begin
        if (rst) begin
            gate_cnt    <= '0;
            idle_cnt    <= '0;
            rate_cnt    <= '0;
            rate        <= '0;
            adc_missing <= 1'b1;
        end else begin
            if (gate_cnt == GW'(GATE-1)) begin
                gate_cnt <= '0;
                rate     <= rate_cnt + 32'(samp_valid);
                rate_cnt <= '0;
            end else begin
                gate_cnt <= gate_cnt + 1'b1;
                rate_cnt <= rate_cnt + 32'(samp_valid);
            end

            if (take) begin
                idle_cnt    <= '0;
                adc_missing <= 1'b0;
            end else if (idle_cnt == TW'(TIMEOUT)) begin
                adc_missing <= 1'b1;
            end else begin
                idle_cnt <= idle_cnt + 1'b1;
            end
        end
    end
endmodule
