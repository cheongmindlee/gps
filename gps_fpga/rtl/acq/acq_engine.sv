// Satellite search by parallel code-phase FFT correlation.
//
// One FFT core does all three kinds of transform:
//   SPEC   signal spectrum of every recorded millisecond, twice: as recorded (half = 0) and shifted down
//          by 500 Hz (half = 1).  Stored as 10+10 bits plus a block exponent.
//   CODE   spectrum of the C/A code of the satellite under test.
//   CORR   conj(S[k + shift]) * C[k] -> forward FFT.  Its magnitude equals that of the inverse FFT of
//          S * conj(C), i.e. the circular correlation at all 2^AW code phases at once.
// A Doppler step of 1 kHz is a rotation of the spectrum by one bin, so no new signal FFT is needed per
// Doppler bin; the two half-bin sets give 500 Hz steps.
//
// |correlation|^2 is summed over n_blk milliseconds (non-coherent integration).  The largest sum over
// all code phases and Doppler bins is reported with the mean of its row, which is the noise floor.
//
// Time per satellite = (1 + n_dopp * n_blk) * ~33,000 clocks; 41 Doppler bins x 8 ms at 100 MHz = 0.11 s.
//
// Result record (4 words at 4*(PRN-1)):
//   0  [31] searched  [30] found  [29:24] PRN  [23:16] Doppler bin, signed, 500 Hz units
//      [AW-1:0] delay of the code at the first recorded sample, in 1/2^AW ms
//   1  peak power        2  mean power of that Doppler row
//   3  [31:16] power one code step before the peak  [15:0] one step after   (peak power >> 12 scale)
module acq_engine #(
    parameter int AW = 12,
    parameter int BW = 3,
    parameter int DW = 18,
    parameter     TW_FILE = ""
)(
    input  logic               clk,
    input  logic               rst,

    // settings are copied when `start` is accepted
    input  logic               start,          // pulse, ignored while busy
    input  logic               abort,
    input  logic [31:0]        prn_mask,       // bit 0 = PRN 1
    input  logic signed [7:0]  dopp_first,     // first Doppler bin, 500 Hz units
    input  logic [7:0]         dopp_count,
    input  logic [4:0]         n_blk_in,       // milliseconds, limited to 1 .. 2^BW
    input  logic [7:0]         thresh_in,      // found when peak / mean >= thresh / 8

    output logic               cap_start,
    output logic [BW:0]        n_blk,
    input  logic               cap_done,
    output logic [BW+AW-1:0]   smp_raddr,      // sample RAM, read latency 2
    input  logic [9:0]         smp_rdata,

    output logic               res_we,
    output logic [6:0]         res_waddr,
    output logic [31:0]        res_wdata,

    output logic               busy,
    output logic               done,           // pulse
    output logic [5:0]         cur_prn,
    output logic [31:0]        found_mask
);
    localparam int N   = 1 << AW;
    localparam int NW  = BW + 1;
    localparam int AW1 = AW + 1;
    localparam int DW1 = DW + 1;
    localparam int PA  = 28;                   // power accumulator width
    localparam int RW  = PA + AW;              // row sum
    localparam int FW  = PA + 8;               // threshold product

    // ================================================================ sequencer
    typedef enum logic [3:0] {
        S_IDLE, S_CAPTURE, S_SPEC, S_NEXT_PRN, S_CODE, S_CORR, S_EVAL, S_METRIC0, S_METRIC1, S_REPORT, S_DONE
    } state_t;
    state_t state;

    typedef enum logic [1:0] {OP_SPEC, OP_CODE, OP_CORR} op_t;
    op_t  op;

    typedef enum logic [2:0] {T_IDLE, T_LOAD, T_LFLUSH, T_GO, T_BUSY, T_READ, T_RFLUSH} tstate_t;
    tstate_t tstate;

    logic          t_start, t_done;            // one load + FFT + readout
    logic [AW-1:0] n;                          // load / read index
    logic [4:0]    flush;

    logic [BW-1:0]      blk;
    logic               half;
    logic               last_blk;
    logic [31:0]        todo;
    logic [5:0]         prn;
    logic [7:0]         dcnt;
    logic signed [7:0]  dbin;
    logic               first_dopp;
    logic signed [7:0]  dfirst;
    logic [7:0]         dcount, thresh;

    assign busy     = (state != S_IDLE);
    assign cur_prn  = prn;
    assign last_blk = ({1'b0, blk} == n_blk - 1'b1);

    // ================================================================ FFT core
    logic                 fft_clr, fft_start, fft_busy, fft_done;
    logic [5:0]           fft_exp;
    logic                 ld_v;
    logic [AW-1:0]        ld_a;
    logic signed [DW-1:0] ld_re, ld_im, rd_re, rd_im;
    logic                 rd_en, rd_v;

    fft_bfp #(.AW(AW), .DW(DW), .TW_FILE(TW_FILE)) u_fft (
        .clk(clk), .clr(fft_clr),
        .start(fft_start), .busy(fft_busy), .done(fft_done), .exponent(fft_exp),
        .load_valid(ld_v), .load_addr(ld_a), .load_re(ld_re), .load_im(ld_im),
        .rd_en(rd_en), .rd_addr(n), .rd_valid(rd_v), .rd_re(rd_re), .rd_im(rd_im));

    // ================================================================ transform sequencer
    logic loading;
    assign loading = (tstate == T_LOAD);
    assign rd_en   = (tstate == T_READ);

    always_ff @(posedge clk) begin
        fft_start <= 1'b0;
        t_done    <= 1'b0;
        fft_clr   <= rst | abort;
        if (rst || abort) begin
            tstate <= T_IDLE;
            n      <= '0;
            flush  <= '0;
        end else begin
            case (tstate)
                T_IDLE: begin
                    n <= '0;
                    if (t_start) tstate <= T_LOAD;
                end
                T_LOAD: begin
                    n <= n + 1'b1;
                    flush <= '0;
                    if (n == AW'(N-1)) tstate <= T_LFLUSH;
                end
                T_LFLUSH: begin                       // operand pipeline is 7 clocks deep
                    flush <= flush + 1'b1;
                    if (flush == 5'd12) begin
                        fft_start <= 1'b1;
                        tstate    <= T_GO;
                    end
                end
                T_GO: if (fft_busy) tstate <= T_BUSY; // `done` is still high from the last run
                T_BUSY: begin
                    n     <= '0;
                    flush <= '0;
                    if (fft_done) tstate <= T_READ;
                end
                T_READ: begin
                    n <= n + 1'b1;
                    if (n == AW'(N-1)) tstate <= T_RFLUSH;
                end
                default: begin                        // T_RFLUSH: sink pipeline is 9 clocks deep
                    flush <= flush + 1'b1;
                    if (flush == 5'd15) begin
                        t_done <= 1'b1;
                        tstate <= T_IDLE;
                    end
                end
            endcase
        end
    end

    // ================================================================ operand pipeline (load side)
    // clock 1: RAM addresses   2-3: RAM read   4: operands registered   5: products   6: sums   7: to FFT
    logic [6:1]    v;
    logic [AW-1:0] a [1:6];
    always_ff @(posedge clk) begin
        if (rst || abort) v <= '0;
        else              v <= {v[5:1], loading};
        a[1] <= n;
        for (int i = 2; i <= 6; i++) a[i] <= a[i-1];
    end

    logic signed [6:0] shift_bins;                    // whole kHz
    assign shift_bins = 7'(dbin >>> 1);

    // ---- signal spectra
    logic                 spec_we;
    logic [BW+AW:0]       spec_waddr, spec_raddr;     // {block, half, bin}
    logic [19:0]          spec_wdata, spec_rdata;
    ram_banked #(.BW(BW+1), .AW(AW), .W(20)) u_spec (
        .clk(clk), .we(spec_we), .waddr(spec_waddr), .wdata(spec_wdata),
        .raddr(spec_raddr), .rdata(spec_rdata));

    // ---- code spectrum
    logic          code_we;
    logic [AW-1:0] sink_a, code_raddr;
    logic [19:0]   sink_wdata, code_rdata0, code_rdata;
    ram_sdp #(.AW(AW), .W(20)) u_code (
        .clk(clk), .we(code_we), .waddr(sink_a), .wdata(sink_wdata),
        .raddr(code_raddr), .rdata(code_rdata0));

    always_ff @(posedge clk) begin
        smp_raddr  <= {blk, n};
        spec_raddr <= {blk, dbin[0], AW'(n + AW'(shift_bins))};
        code_raddr <= n;
        code_rdata <= code_rdata0;
    end

    // ---- sampled C/A code: chip index = floor(n * 1023 / 2^AW), exact
    logic          gen_load, gen_step, gen_chip;
    logic [9:0]    g2i, gen_idx;
    logic [AW:0]   chip_acc;
    logic [AW-1:0] gen_frac;
    logic [4:1]    chip_d;
    ca_code_gen u_gen (
        .clk(clk), .load(gen_load), .step(gen_step), .g2_init(g2i), .chip(gen_chip), .idx(gen_idx));
    assign gen_load = (tstate == T_IDLE);
    assign chip_acc = {1'b0, gen_frac} + AW1'(1023);
    assign gen_step = loading && chip_acc[AW];
    always_ff @(posedge clk) begin
        g2i    <= gps_pkg::g2_init(prn);
        chip_d <= {chip_d[3:1], gen_chip};
        if (!loading) gen_frac <= '0;
        else          gen_frac <= chip_acc[AW-1:0];
    end

    // ---- two real multipliers per output, shared by SPEC (rotation) and CORR (spectral product)
    //      out = (x_re + j x_im) * (y_re + j y_im)
    logic signed [9:0]  xr, xi, yr, yi;
    logic signed [19:0] p_rr, p_ii, p_ri, p_ir;
    logic signed [20:0] s_re, s_im;
    logic               chip5, chip6, chip4;
    logic [4:0]         rot;                          // 500 Hz: half a turn per ms
    assign rot = half ? a[3][AW-1 -: 4] + {4'b0, a[3][AW-5]} : 5'd0;

    logic signed [3:0] rot_c, rot_s;
    assign rot_c = gps_pkg::cos32(rot);
    assign rot_s = gps_pkg::sin32(rot);
	 
	 logic signed [4:0] rot_ns;
	 assign rot_ns = -{rot_s[3], rot_s};

    logic signed [9:0] spec_re, spec_im, code_re, code_im;
    assign {spec_im, spec_re} = spec_rdata;
    assign {code_im, code_re} = code_rdata;

    always_ff @(posedge clk) begin
        chip4 <= chip_d[3];
        chip5 <= chip4;
        chip6 <= chip5;
        if (op == OP_SPEC) begin
            xr <= 10'($signed(smp_rdata[4:0]));
            xi <= 10'($signed(smp_rdata[9:5]));
            yr <=  10'(rot_c);                        // exp(-j 2 pi 500 t)
            yi <= 10'(rot_ns);
        end else begin
            xr <=  spec_re;
            xi <= -spec_im;                           // conj(S)
            yr <=  code_re;
            yi <=  code_im;
        end
        p_rr <= xr * yr;
        p_ii <= xi * yi;
        p_ri <= xr * yi;
        p_ir <= xi * yr;
        s_re <= 21'(p_rr) - 21'(p_ii);
        s_im <= 21'(p_ri) + 21'(p_ir);
    end

    always_ff @(posedge clk) begin
        ld_v <= v[6];
        ld_a <= a[6];
        case (op)
            OP_SPEC: begin                            // |s| <= 15*7*sqrt2 = 149 -> 0.58 FS
                ld_re <= {s_re[8:0], 9'b0};
                ld_im <= {s_im[8:0], 9'b0};
            end
            OP_CODE: begin                            // +-0.5 FS, real
                ld_re <= chip6 ? -(DW'(1) <<< (DW-2)) : (DW'(1) <<< (DW-2));
                ld_im <= '0;
            end
            default: begin                            // |s| <= 2*511^2 -> 0.996 FS after >> 2
                ld_re <= s_re[19:2];
                ld_im <= s_im[19:2];
            end
        endcase
    end

    // ================================================================ sink side (readout)
    logic [AW-1:0] sink_n;
    logic [5:0]    spec_exp [0:(2<<BW)-1];            // exponent of every stored spectrum

    // 18 -> 10 bits, rounded.  Values are within +-0.905 FS, so only the clip at +511 can trigger.
    function automatic logic signed [9:0] to10(input logic signed [DW-1:0] x);
        logic signed [DW:0] r;
        r = (DW1'(x) + DW1'(1 << (DW-11))) >>> (DW-10);
        if (r > 511)       to10 =  10'sd511;
        else if (r < -511) to10 = -10'sd511;
        else               to10 = r[9:0];
    endfunction

    always_ff @(posedge clk) begin
        if (tstate == T_IDLE) sink_n <= '0;
        else if (rd_v)        sink_n <= sink_n + 1'b1;

        sink_a     <= sink_n;
        sink_wdata <= {to10(rd_im), to10(rd_re)};
        code_we    <= rd_v && (op == OP_CODE);
        spec_we    <= rd_v && (op == OP_SPEC);
        spec_waddr <= {blk, half, sink_n};
        if (rd_v && op == OP_SPEC && sink_n == 0) spec_exp[{blk, half}] <= fft_exp;
    end
    assign spec_wdata = sink_wdata;

    // ---- power, aligned to a common exponent
    // p1: squares   p2: sum   p3: scaled   p4: accumulator word + p3   p5: written back / peak search
    logic [5:1]         pv;
    logic [AW-1:0]      pa [1:5];
    logic [2*DW-1:0]    sq_re, sq_im, pw;
    logic [PA-1:0]      pw_s, acc_q, acc_new;
    logic [PA:0]        acc_sum;
    logic               acc_we;
    logic signed [7:0]  e_tot, e_ref, e_diff;
    logic [5:0]         pshift;
    logic               have_ref;
    logic               first_blk;
    assign first_blk = (blk == 0);

    ram_sdp #(.AW(AW), .W(PA)) u_acc (
        .clk(clk), .we(acc_we), .waddr(pa[4]), .wdata(acc_new),
        .raddr(pa[2]), .rdata(acc_q));

    logic [2*DW-1:0] pw_shifted;
    assign pw_shifted = pw >> pshift;
    assign acc_sum    = {1'b0, pw_s} + (first_blk ? '0 : {1'b0, acc_q});

    // Exponents add: spectrum block + correlation transform.  The first correlation of a satellite sets
    // the reference so every Doppler bin and block of that satellite is summed on one scale.
    always_ff @(posedge clk) begin
        e_tot <= 8'({2'b0, spec_exp[{blk, dbin[0]}]}) + 8'({2'b0, fft_exp});
        if (state == S_NEXT_PRN)
            have_ref <= 1'b0;
        else if (tstate == T_READ && op == OP_CORR && n == AW'(1) && !have_ref) begin
            e_ref    <= e_tot;
            have_ref <= 1'b1;
        end
        e_diff <= e_tot - e_ref;
        // 14: leaves noise near 2^15 per block, so 8 blocks of a 100x peak still fit in 28 bits
        if (e_diff >= 7)        pshift <= 6'd0;
        else if (e_diff <= -11) pshift <= 6'd36;
        else                    pshift <= 6'(8'sd14 - (e_diff <<< 1));
    end

    always_ff @(posedge clk) begin
        if (rst || abort) pv <= '0;
        else              pv <= {pv[4:1], rd_v && (op == OP_CORR)};
        pa[1] <= sink_n;
        for (int i = 2; i <= 5; i++) pa[i] <= pa[i-1];

        sq_re <= rd_re * rd_re;
        sq_im <= rd_im * rd_im;
        pw    <= sq_re + sq_im;
        pw_s  <= (|pw_shifted[2*DW-1:PA]) ? '1 : pw_shifted[PA-1:0];
        acc_new <= acc_sum[PA] ? '1 : acc_sum[PA-1:0];
    end
    assign acc_we = pv[4];

    // ---- peak search over the finished row (last block of a Doppler bin), with circular neighbours
    logic [PA-1:0]    row_max, row_prev, row_next, row_first, last_val;
    logic [AW-1:0]    row_idx;
    logic [PA+AW-1:0] row_sum;
    logic             want_next;
    logic             row_v;
    logic [PA-1:0]    row_d;
    logic [AW-1:0]    row_a;

    always_ff @(posedge clk) begin
        row_v <= pv[4] && last_blk && !rst && !abort;
        row_d <= acc_new;
        row_a <= pa[4];
        if (row_v) begin
            last_val  <= row_d;
            want_next <= 1'b0;
            if (row_a == 0) begin
                row_first <= row_d;
                row_sum   <= RW'(row_d);
            end else begin
                row_sum   <= row_sum + RW'(row_d);
            end
            if (want_next && row_a != 0) row_next <= row_d;
            if (row_a == 0 || row_d > row_max) begin
                row_max   <= row_d;
                row_idx   <= row_a;
                row_prev  <= last_val;
                want_next <= 1'b1;
            end
        end
    end

    // ================================================================ best cell of the satellite
    logic [PA-1:0]      best_max, best_mean, best_prev, best_next;
    logic [AW-1:0]      best_idx;
    logic signed [7:0]  best_bin;
    logic [PA+7:0]      floor_x;
    logic [PA+2:0]      peak_x8;
    logic               found;
    logic [1:0]         rep;
    logic [4:0]         eval_wait;

    // lowest set bit of `todo`, registered: `todo` changes thousands of clocks before the result is used
    logic [5:0]  pick, pick_q;
    logic [31:0] pick_bit;
    always_comb begin
        pick = 6'd0;
        for (int i = 31; i >= 0; i--)
            if (todo[i]) pick = 6'(i + 1);
    end
    always_ff @(posedge clk) begin
        pick_q   <= pick;
        pick_bit <= todo & (~todo + 1'b1);
    end

    always_ff @(posedge clk) begin
        t_start   <= 1'b0;
        cap_start <= 1'b0;
        res_we    <= 1'b0;
        done      <= 1'b0;

        if (rst || abort) begin
            state      <= S_IDLE;
            op         <= OP_SPEC;
            blk        <= '0;
            half       <= 1'b0;
            prn        <= '0;
            dcnt       <= '0;
            dbin       <= '0;
            first_dopp <= 1'b1;
            todo       <= '0;
            if (rst) begin
                found_mask <= '0;
                n_blk      <= NW'(1);
                dfirst     <= '0;
                dcount     <= '0;
                thresh     <= '0;
            end
        end else begin
            case (state)
                S_IDLE: if (start) begin
                    todo       <= prn_mask;
                    found_mask <= '0;
                    dfirst     <= dopp_first;
                    dcount     <= dopp_count;
                    thresh     <= thresh_in;
                    if (n_blk_in == 0)              n_blk <= NW'(1);
                    else if (n_blk_in > 5'(1 << BW)) n_blk <= NW'(1 << BW);
                    else                            n_blk <= n_blk_in[BW:0];
                    cap_start  <= 1'b1;
                    state      <= S_CAPTURE;
                end

                S_CAPTURE: if (cap_done) begin
                    op      <= OP_SPEC;
                    blk     <= '0;
                    half    <= 1'b0;
                    t_start <= 1'b1;
                    state   <= S_SPEC;
                end

                S_SPEC: if (t_done) begin
                    half <= ~half;
                    if (half) blk <= blk + 1'b1;
                    if (half && last_blk) state   <= S_NEXT_PRN;
                    else                  t_start <= 1'b1;
                end

                S_NEXT_PRN: begin
                    blk  <= '0;
                    half <= 1'b0;
                    prn  <= pick_q;
                    if (pick_q == 0) state <= S_DONE;
                    else begin
                        todo      <= todo & ~pick_bit;
                        op        <= OP_CODE;
                        eval_wait <= '0;
                        state     <= S_CODE;
                    end
                end

                S_CODE: begin                         // let g2i and the generator load settle
                    if (eval_wait != 5'd4) begin
                        eval_wait <= eval_wait + 1'b1;
                        if (eval_wait == 5'd3) t_start <= 1'b1;
                    end else if (t_done) begin
                        op         <= OP_CORR;
                        dbin       <= dfirst;
                        dcnt       <= dcount;
                        first_dopp <= 1'b1;
                        t_start    <= 1'b1;
                        state      <= S_CORR;
                    end
                end

                S_CORR: if (t_done) begin
                    if (last_blk) state <= S_EVAL;
                    else begin
                        blk     <= blk + 1'b1;
                        t_start <= 1'b1;
                    end
                end

                S_EVAL: begin
                    if (first_dopp || row_max > best_max) begin
                        best_max  <= row_max;
                        best_mean <= PA'(row_sum >> AW);
                        best_idx  <= row_idx;
                        best_bin  <= dbin;
                        best_prev <= (row_idx == 0)        ? last_val  : row_prev;
                        best_next <= (row_idx == AW'(N-1)) ? row_first : row_next;
                    end
                    first_dopp <= 1'b0;
                    blk        <= '0;
                    dbin       <= dbin + 1'b1;
                    dcnt       <= dcnt - 1'b1;
                    if (dcnt <= 8'd1) state <= S_METRIC0;
                    else begin
                        t_start <= 1'b1;
                        state   <= S_CORR;
                    end
                end

                S_METRIC0: begin
                    floor_x <= best_mean * thresh;
                    peak_x8 <= {best_max, 3'b000};
                    state   <= S_METRIC1;
                end

                S_METRIC1: begin
                    found <= (FW'(peak_x8) >= floor_x) && (best_mean != 0);
                    rep   <= '0;
                    state <= S_REPORT;
                end

                S_REPORT: begin
                    res_we    <= 1'b1;
                    res_waddr <= {5'(prn - 6'd1), rep};
                    case (rep)
                        2'd0:    res_wdata <= {1'b1, found, prn, best_bin, 16'(best_idx)};
                        2'd1:    res_wdata <= 32'(best_max);
                        2'd2:    res_wdata <= 32'(best_mean);
                        default: res_wdata <= {best_prev[PA-1:12], best_next[PA-1:12]};
                    endcase
                    rep <= rep + 1'b1;
                    if (rep == 2'd3) begin
                        if (found) found_mask[5'(prn - 6'd1)] <= 1'b1;
                        state <= S_NEXT_PRN;
                    end
                end

                default: begin                        // S_DONE
                    done  <= 1'b1;
                    prn   <= '0;
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
