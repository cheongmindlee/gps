// GPS L1 C/A receiver baseband, board independent.
//
//   ADC pins -> adc_frontend -+-> acq_capture -> sample RAM -> acq_engine (FFT search) -> results
//                             +-> tracking_channel x N_CH -> dump_writer (FIFO) ---------> SPI -> ESP32
//                                   ^ NCO settings from the ESP32's loop filters <--------+
//
// One clock domain.  clk must be at least 5 x the ADC rate and 8 x the SPI clock.
module gps_rx_core #(
    parameter int CLK_HZ  = 100_000_000,
    parameter int FS_HZ   = 4_000_000,       // ADC sample rate
    parameter int ADC_W   = 1,               // bits per I and per Q sample
    parameter int ADC_FMT = 0,               // 0 two's complement / sign bit, 1 sign-magnitude, 2 offset binary
    parameter bit IQ      = 1'b1,            // 0: real samples, Q input ignored
    parameter int N_CH    = 8,               // tracking channels, 1 .. 16
    parameter int AW      = 12,              // search FFT size = 2^AW points per ms
    parameter int BW      = 3,               // search integrates up to 2^BW ms
    parameter int FIFO_AW = 11,              // correlator FIFO: 2^FIFO_AW words
    parameter     TW_FILE = ""               // twiddle table file, "" = compute at elaboration
)(
    input  logic             clk,
    input  logic             rst,

    input  logic             adc_clk,
    input  logic [ADC_W-1:0] adc_i,
    input  logic [ADC_W-1:0] adc_q,

    input  logic             spi_sclk,
    input  logic             spi_cs_n,
    input  logic             spi_mosi,
    output logic             spi_miso,
    output logic             spi_miso_oe,
    output logic             irq,

    output logic             tic_pulse,       // one clk per measurement tick
    output logic             adc_missing,
    output logic             acq_busy,
    output logic [5:0]       acq_prn,
    output logic [31:0]      acq_found,
    output logic [N_CH-1:0]  ch_running,
    output logic             fifo_overflow
);
    // synthesis translate_off
    initial begin
        if (N_CH < 1 || N_CH > 16)  $error("gps_rx_core: N_CH must be 1..16");
        if (CLK_HZ < 5 * FS_HZ)     $error("gps_rx_core: clk must be at least 5 x the ADC rate");
        if (BW > 3)                 $error("gps_rx_core: BUILD register holds at most 8 ms (BW = 3)");
    end
    // synthesis translate_on

    // ---------------------------------------------------------------- samples
    logic                 samp_valid;
    logic signed [gps_pkg::SW-1:0] samp_i, samp_q;
    logic [47:0]          samp_cnt;
    logic                 fe_fall_edge, fe_conj, fe_dc_en, fe_agc_hold;
    logic [19:0]          fe_level;
    logic [17:0]          fe_gain;
    logic [31:0]          fe_rate;

    adc_frontend #(.ADC_W(ADC_W), .ADC_FMT(ADC_FMT), .IQ(IQ), .CLK_HZ(CLK_HZ)) u_fe (
        .clk(clk), .rst(rst),
        .adc_clk(adc_clk), .adc_i(adc_i), .adc_q(adc_q),
        .cfg_fall_edge(fe_fall_edge), .cfg_conj(fe_conj), .cfg_dc_en(fe_dc_en), .cfg_agc_hold(fe_agc_hold),
        .samp_valid(samp_valid), .samp_i(samp_i), .samp_q(samp_q), .samp_cnt(samp_cnt),
        .level(fe_level), .gain(fe_gain), .rate(fe_rate), .adc_missing(adc_missing));

    // ---------------------------------------------------------------- satellite search
    logic               acq_start, acq_abort, acq_done, cap_start, cap_done;
    logic [31:0]        acq_mask, acq_if_inc;
    logic signed [7:0]  acq_dopp_first;
    logic [7:0]         acq_dopp_count, acq_thresh;
    logic [4:0]         acq_n_blk;
    logic [BW:0]        n_blk;
    logic [47:0]        acq_first_cnt;
    logic [2:0]         acq_scale;
    logic               smp_we;
    logic [BW+AW-1:0]   smp_waddr, smp_raddr;
    logic [9:0]         smp_wdata, smp_rdata;
    logic               res_we;
    logic [6:0]         res_waddr;
    logic [31:0]        res_wdata;

    acq_capture #(.FS_HZ(FS_HZ), .AW(AW), .BW(BW)) u_cap (
        .clk(clk), .rst(rst),
        .samp_valid(samp_valid), .samp_i(samp_i), .samp_q(samp_q), .samp_cnt(samp_cnt),
        .start(cap_start), .abort(acq_abort), .n_blk(n_blk), .if_inc(acq_if_inc),
        .done(cap_done), .first_cnt(acq_first_cnt), .scale(acq_scale),
        .we(smp_we), .waddr(smp_waddr), .wdata(smp_wdata));

    ram_banked #(.BW(BW), .AW(AW), .W(10)) u_smp (
        .clk(clk), .we(smp_we), .waddr(smp_waddr), .wdata(smp_wdata),
        .raddr(smp_raddr), .rdata(smp_rdata));

    acq_engine #(.AW(AW), .BW(BW), .DW(18), .TW_FILE(TW_FILE)) u_acq (
        .clk(clk), .rst(rst),
        .start(acq_start), .abort(acq_abort), .prn_mask(acq_mask),
        .dopp_first(acq_dopp_first), .dopp_count(acq_dopp_count),
        .n_blk_in(acq_n_blk), .thresh_in(acq_thresh),
        .cap_start(cap_start), .n_blk(n_blk), .cap_done(cap_done),
        .smp_raddr(smp_raddr), .smp_rdata(smp_rdata),
        .res_we(res_we), .res_waddr(res_waddr), .res_wdata(res_wdata),
        .busy(acq_busy), .done(acq_done), .cur_prn(acq_prn), .found_mask(acq_found));

    // ---------------------------------------------------------------- tracking channels
    logic               tic;
    logic [N_CH-1:0]    ch_start, ch_stop, ch_upd_clear, ch_upd_set, ch_armed, ch_late, snap_valid;
    logic [N_CH-1:0][31:0] ch_carr, ch_code, ch_phase0, ch_start_i;      // one element per channel
    logic [N_CH-1:0][5:0]  ch_prn;
    logic [N_CH-1:0][7:0]  ch_spacing;
    logic [N_CH-1:0][31:0] snap_epoch, snap_code, snap_cyc, snap_frac;
    logic [N_CH-1:0]    d_req, d_ack;
    logic [N_CH-1:0][15:0] d_epoch;
    logic [N_CH-1:0]       d_new;
    logic [N_CH-1:0][23:0] d_ip, d_qp, d_ie, d_qe, d_il, d_ql;

    genvar c;
    generate
        for (c = 0; c < N_CH; c = c + 1) begin : g_ch
            tracking_channel u_ch (
                .clk(clk), .rst(rst),
                .samp_valid(samp_valid), .samp_i(samp_i), .samp_q(samp_q), .samp_idx(samp_cnt[31:0]),
                .tic(tic),
                .start(ch_start[c]), .stop(ch_stop[c]),
                .upd_clear(ch_upd_clear[c]), .upd_set(ch_upd_set[c]),
                .prn(ch_prn[c]), .carr_inc(ch_carr[c]), .code_inc(ch_code[c]),
                .code_phase0(ch_phase0[c]), .start_idx(ch_start_i[c]), .spacing(ch_spacing[c]),
                .running(ch_running[c]), .armed(ch_armed[c]), .late(ch_late[c]),
                .dump_req(d_req[c]), .dump_ack(d_ack[c]), .dump_epoch(d_epoch[c]), .dump_nco_new(d_new[c]),
                .dump_ip(d_ip[c]), .dump_qp(d_qp[c]), .dump_ie(d_ie[c]),
                .dump_qe(d_qe[c]), .dump_il(d_il[c]), .dump_ql(d_ql[c]),
                .snap_valid(snap_valid[c]), .snap_epoch(snap_epoch[c]), .snap_code(snap_code[c]),
                .snap_cyc(snap_cyc[c]), .snap_frac(snap_frac[c]));
        end
    endgenerate

    logic             fifo_flush, fifo_pop;
    logic [2:0]       dump_shift;
    logic [31:0]      fifo_data;
    logic [FIFO_AW:0] fifo_count;

    dump_writer #(.N_CH(N_CH), .AW(FIFO_AW)) u_dump (
        .clk(clk), .rst(rst), .flush(fifo_flush), .dump_shift(dump_shift),
        .req(d_req), .ack(d_ack), .epoch(d_epoch), .nco_new(d_new),
        .ip(d_ip), .qp(d_qp), .ie(d_ie), .qe(d_qe), .il(d_il), .ql(d_ql),
        .rd_data(fifo_data), .rd_pop(fifo_pop), .count(fifo_count), .overflow(fifo_overflow));

    // ---------------------------------------------------------------- ESP32 interface
    logic [11:0] bus_addr;
    logic        rd_req, rd_commit, wr_req, spi_error;
    logic [31:0] rd_data, wr_data, status_word;

    spi_slave u_spi (
        .clk(clk), .rst(rst),
        .sclk(spi_sclk), .cs_n(spi_cs_n), .mosi(spi_mosi), .miso(spi_miso), .miso_oe(spi_miso_oe),
        .status_word(status_word),
        .addr(bus_addr), .rd_req(rd_req), .rd_data(rd_data), .rd_commit(rd_commit),
        .wr_req(wr_req), .wr_data(wr_data), .frame_error(spi_error));

    gps_regs #(.FS_HZ(FS_HZ), .N_CH(N_CH), .ADC_W(ADC_W), .IQ(IQ), .AW(AW), .BW(BW), .FIFO_AW(FIFO_AW)) u_regs (
        .clk(clk), .rst(rst),
        .addr(bus_addr), .rd_data(rd_data), .rd_req(rd_req), .rd_commit(rd_commit),
        .wr_req(wr_req), .wr_data(wr_data), .spi_error(spi_error),
        .status_word(status_word), .irq(irq),
        .fe_fall_edge(fe_fall_edge), .fe_conj(fe_conj), .fe_dc_en(fe_dc_en), .fe_agc_hold(fe_agc_hold),
        .fe_level(fe_level), .fe_gain(fe_gain), .fe_rate(fe_rate), .adc_missing(adc_missing),
        .samp_valid(samp_valid), .samp_cnt(samp_cnt), .tic(tic),
        .acq_start(acq_start), .acq_abort(acq_abort), .acq_mask(acq_mask),
        .acq_dopp_first(acq_dopp_first), .acq_dopp_count(acq_dopp_count),
        .acq_n_blk(acq_n_blk), .acq_thresh(acq_thresh), .acq_if_inc(acq_if_inc),
        .acq_busy(acq_busy), .acq_done(acq_done), .acq_prn(acq_prn), .acq_found(acq_found),
        .acq_first_cnt(acq_first_cnt), .acq_scale(acq_scale),
        .res_we(res_we), .res_waddr(res_waddr), .res_wdata(res_wdata),
        .ch_start(ch_start), .ch_stop(ch_stop), .ch_upd_clear(ch_upd_clear), .ch_upd_set(ch_upd_set),
        .ch_carr(ch_carr), .ch_code(ch_code), .ch_phase0(ch_phase0), .ch_start_i(ch_start_i),
        .ch_prn(ch_prn), .ch_spacing(ch_spacing),
        .ch_running(ch_running), .ch_armed(ch_armed), .ch_late(ch_late),
        .snap_valid(snap_valid), .snap_epoch(snap_epoch), .snap_code(snap_code),
        .snap_cyc(snap_cyc), .snap_frac(snap_frac),
        .fifo_flush(fifo_flush), .dump_shift(dump_shift), .fifo_data(fifo_data),
        .fifo_pop(fifo_pop), .fifo_count(fifo_count), .fifo_overflow(fifo_overflow));

    always_ff @(posedge clk) tic_pulse <= tic & samp_valid;
endmodule
