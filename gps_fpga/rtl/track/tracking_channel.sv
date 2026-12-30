// One satellite tracking channel: carrier NCO, code NCO, C/A generator and the early / prompt /
// late correlators.  The loops are closed in the ESP32; this block only does the per-sample work.
//
// Every ADC sample while running:
//     baseband = sample * exp(-j*carrier_phase)
//     E, P, L += baseband * code(code_phase + spacing), code(code_phase), code(code_phase - spacing)
// At each C/A code period boundary (~1 ms) the six sums are handed to the dump writer and restart.
//
// Phase words
//     carr_inc    2^32 = one cycle per sample, signed (includes any IF)
//     code_inc    2^32 = one chip per sample
//     code_phase  [31:22] chip 0..1022, [21:0] fraction of a chip
//
// Start: the channel waits for ADC sample number `start_idx` and gives exactly that sample the code
// phase `code_phase0` and carrier phase 0.  A start index that has already passed sets `late`.
//
// NCO updates are double buffered.  A new (carr_inc, code_inc) pair takes effect together at the
// next code period boundary, so each integration sees one constant frequency and the loop delay
// is an exact number of milliseconds regardless of ESP32 timing jitter.
//
// TIC: on the sample marked `tic` the complete state of code and carrier phase is copied to the
// snap_* registers.  All channels see the same sample, which is what makes the differences between
// satellites (pseudoranges) meaningful.
module tracking_channel (
    input  logic                 clk,
    input  logic                 rst,

    input  logic                 samp_valid,
    input  logic signed [gps_pkg::SW-1:0] samp_i,
    input  logic signed [gps_pkg::SW-1:0] samp_q,
    input  logic [31:0]          samp_idx,
    input  logic                 tic,             // qualifies samp_valid

    input  logic                 start,           // pulses
    input  logic                 stop,
    input  logic                 upd_clear,       // carr_inc register was written
    input  logic                 upd_set,         // code_inc register was written
    input  logic [5:0]           prn,
    input  logic [31:0]          carr_inc,
    input  logic [31:0]          code_inc,
    input  logic [31:0]          code_phase0,
    input  logic [31:0]          start_idx,
    input  logic [7:0]           spacing,         // early-prompt distance, 1/256 chip

    output logic                 running,
    output logic                 armed,           // waiting for start_idx
    output logic                 late,            // start_idx was in the past; channel is idle

    output logic                 dump_req,
    input  logic                 dump_ack,
    output logic [15:0]          dump_epoch,
    output logic                 dump_nco_new,    // first integration with a new NCO pair
    output logic signed [23:0]   dump_ip, dump_qp, dump_ie, dump_qe, dump_il, dump_ql,

    output logic                 snap_valid,
    output logic [31:0]          snap_epoch,
    output logic [31:0]          snap_code,
    output logic [31:0]          snap_cyc,
    output logic [31:0]          snap_frac
);
    typedef enum logic [1:0] {S_IDLE, S_PRIME, S_ARMED, S_RUN} state_t;
    state_t state;

    assign running = (state == S_RUN);
    assign armed   = (state == S_PRIME) || (state == S_ARMED);

    // ---------------------------------------------------------------- code generator with one chip
    // of look-ahead: c_next / c_cur / c_prev are chips k+1, k, k-1
    logic       gen_step, gen_chip;
    logic [9:0] gen_idx_unused;
    logic [9:0] g2i;
    logic       c_next, c_cur, c_prev;
    logic       chip_adv;
    logic [11:0] prime_cnt;

    ca_code_gen u_gen (
        .clk(clk), .load(start), .step(gen_step), .g2_init(g2i),
        .chip(gen_chip), .idx(gen_idx_unused));

    always_ff @(posedge clk) g2i <= gps_pkg::g2_init(prn);

    // ---------------------------------------------------------------- NCOs
    logic [31:0] cf;                 // fraction of a chip
    logic [9:0]  chip;               // prompt chip index
    logic [63:0] carr;               // {whole cycles, fraction}
    logic [31:0] carr_a, code_a;     // increments in use
    logic [31:0] epoch;
    logic        upd_pend, wrapped, nco_new_cur, nco_new_fin;

    logic [32:0] cf_sum;
    logic        go;                 // this sample is processed
    logic        adv, cy;            // one clock later: act on the carry out of the chip fraction

    // Input registers.  The 32-bit comparison with the start sample gets a clock of its own.
    logic                          sv, st, hit;
    logic signed [gps_pkg::SW-1:0] si, sq;
    logic signed [31:0]            wait_left;
    always_ff @(posedge clk) begin
        sv        <= samp_valid & ~rst;
        si        <= samp_i;
        sq        <= samp_q;
        st        <= tic;
        hit       <= (start_idx == samp_idx);
        wait_left <= $signed(start_idx - samp_idx);
    end

    assign cf_sum    = {1'b0, cf} + {1'b0, code_a};
    assign go        = sv && (state == S_RUN || (state == S_ARMED && hit));
    assign chip_adv  = adv && cy;       // samples are at least 5 clocks apart, so this settles in time
    assign gen_step  = (state == S_PRIME) || chip_adv;

    // Early and late replicas are picked from the three chips by comparing the chip fraction with
    // the spacing: early is chip k+1 once fraction + spacing >= 1, late is chip k-1 until fraction
    // >= spacing.  Any spacing from 1/256 to 255/256 chip works.
    logic [8:0] e_sum;
    logic       e_bit, l_bit;
    assign e_sum = {1'b0, cf[31:24]} + {1'b0, spacing};
    assign e_bit = e_sum[8] ? c_next : c_cur;
    assign l_bit = (cf[31:24] >= spacing) ? c_cur : c_prev;

    always_ff @(posedge clk) begin
        if (gen_step) begin
            c_next <= gen_chip;
            c_cur  <= c_next;
            c_prev <= c_cur;
        end

        if (rst) begin
            state       <= S_IDLE;
            late        <= 1'b0;
            upd_pend    <= 1'b0;
            wrapped     <= 1'b0;
            nco_new_cur <= 1'b0;
            nco_new_fin <= 1'b0;
            adv         <= 1'b0;
            cy          <= 1'b0;
            prime_cnt   <= '0;
            epoch       <= '0;
            chip        <= '0;
            cf          <= '0;
            carr        <= '0;
            carr_a      <= '0;
            code_a      <= '0;
        end else begin
            case (state)
                S_IDLE: ;

                S_PRIME: begin                       // spin the generator to the start chip
                    if (prime_cnt == 12'd1) state <= S_ARMED;
                    prime_cnt <= prime_cnt - 1'b1;
                end

                S_ARMED: if (sv) begin
                    if (hit)               state <= S_RUN;
                    else if (wait_left < 0) begin
                        state <= S_IDLE;
                        late  <= 1'b1;
                    end
                end

                S_RUN: ;
            endcase

            adv <= go;
            if (go) begin
                wrapped <= 1'b0;
                cf      <= cf_sum[31:0];
                cy      <= cf_sum[32];
                carr    <= carr + {{32{carr_a[31]}}, carr_a};
            end

            if (chip_adv) begin
                if (chip >= 10'd1022) begin
                    chip        <= '0;
                    epoch       <= epoch + 1'b1;
                    wrapped     <= 1'b1;             // next sample opens a new integration
                    nco_new_fin <= nco_new_cur;
                    nco_new_cur <= upd_pend;
                    if (upd_pend) begin
                        carr_a   <= carr_inc;
                        code_a   <= code_inc;
                        upd_pend <= 1'b0;
                    end
                end else begin
                    chip <= chip + 1'b1;
                end
            end

            // register writes win over the epoch logic of the same clock
            if (upd_clear) upd_pend <= 1'b0;
            if (upd_set)   upd_pend <= 1'b1;

            if (stop) begin
                state <= S_IDLE;
                late  <= 1'b0;
                adv   <= 1'b0;
            end
            if (start) begin
                state       <= S_PRIME;
                adv         <= 1'b0;
                late        <= 1'b0;
                // chip k0 sits in c_cur after k0+2 steps; one extra period makes c_prev valid too
                prime_cnt   <= 12'd1025 + {2'b00, code_phase0[31:22]};
                chip        <= code_phase0[31:22];
                cf          <= {code_phase0[21:0], 10'b0};
                carr        <= '0;
                carr_a      <= carr_inc;
                code_a      <= code_inc;
                epoch       <= '0;
                upd_pend    <= 1'b0;
                wrapped     <= 1'b0;
                nco_new_cur <= 1'b0;
                nco_new_fin <= 1'b0;
            end
        end
    end

    // ---------------------------------------------------------------- phase snapshot
    always_ff @(posedge clk) begin
        if (rst) begin
            snap_valid <= 1'b0;
            {snap_epoch, snap_code, snap_cyc, snap_frac} <= '0;
        end else if (sv && st) begin
            snap_valid <= go;
            snap_epoch <= epoch;
            snap_code  <= {chip, cf[31:10]};
            snap_cyc   <= carr[63:32];
            snap_frac  <= carr[31:0];
        end
    end

    // ---------------------------------------------------------------- correlator pipeline
    localparam int PW = gps_pkg::SW + 4;                      // one product
    localparam int MW = PW + 1;                      // sum of two products

    // stage 1: sample, carrier sample, code chips
    logic                 v1, first1, e1, p1, l1;
    logic signed [gps_pkg::SW-1:0] i1, q1;
    logic signed [3:0]    cos1, sin1;
    logic [4:0]           ph;
    assign ph = gps_pkg::phase32(carr[31:0]);

    // stage 2: products          stage 3: baseband          stage 4: accumulate
    logic                 v2, first2, e2, p2, l2, v3, first3, e3, p3, l3;
    logic signed [PW-1:0] ic, qs, qc, is;
    logic signed [MW-1:0] bi, bq;

    function automatic logic signed [23:0] pm(input logic neg, input logic signed [MW-1:0] x);
		logic signed [23:0] xe;
		xe = 24'(x);
		pm = neg ? -xe : xe;
    endfunction

    logic signed [23:0] a_ip, a_qp, a_ie, a_qe, a_il, a_ql;
    logic               partial;                     // first, incomplete integration after a start

    always_ff @(posedge clk) begin
        i1     <= si;
        q1     <= sq;
        cos1   <= gps_pkg::cos32(ph);
        sin1   <= gps_pkg::sin32(ph);
        e1     <= e_bit;
        p1     <= c_cur;
        l1     <= l_bit;
        first1 <= wrapped;

        ic <= i1 * cos1;
        qs <= q1 * sin1;
        qc <= q1 * cos1;
        is <= i1 * sin1;
        {first2, e2, p2, l2} <= {first1, e1, p1, l1};

        bi <= MW'(ic) + MW'(qs);
        bq <= MW'(qc) - MW'(is);
        {first3, e3, p3, l3} <= {first2, e2, p2, l2};

        if (rst || start || stop) begin
            v1       <= 1'b0;
            v2       <= 1'b0;
            v3       <= 1'b0;
            partial  <= 1'b1;
            dump_req <= 1'b0;
            {a_ip, a_qp, a_ie, a_qe, a_il, a_ql} <= '0;
        end else begin
            v1 <= go;
            v2 <= v1;
            v3 <= v2;
            if (dump_ack) dump_req <= 1'b0;
            if (v3) begin
                if (first3) begin
                    partial      <= 1'b0;
                    dump_req     <= ~partial;
                    dump_epoch   <= epoch[15:0] - 16'd1;    // number of the period just finished
                    dump_nco_new <= nco_new_fin;
                    {dump_ip, dump_qp} <= {a_ip, a_qp};
                    {dump_ie, dump_qe} <= {a_ie, a_qe};
                    {dump_il, dump_ql} <= {a_il, a_ql};
                end
                a_ip <= (first3 ? 24'sd0 : a_ip) + pm(p3, bi);
                a_qp <= (first3 ? 24'sd0 : a_qp) + pm(p3, bq);
                a_ie <= (first3 ? 24'sd0 : a_ie) + pm(e3, bi);
                a_qe <= (first3 ? 24'sd0 : a_qe) + pm(e3, bq);
                a_il <= (first3 ? 24'sd0 : a_il) + pm(l3, bi);
                a_ql <= (first3 ? 24'sd0 : a_ql) + pm(l3, bq);
            end
        end
    end
endmodule
