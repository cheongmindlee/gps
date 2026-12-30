// Register file seen by the ESP32.  Addresses are 32-bit word addresses; docs/INTERFACE.md is the
// programmer's description and fw_ref/gps_fpga_regs.h the C version of this map.
module gps_regs #(
    parameter int FS_HZ   = 4_000_000,
    parameter int N_CH    = 8,
    parameter int ADC_W   = 1,
    parameter bit IQ      = 1'b1,
    parameter int AW      = 12,
    parameter int BW      = 3,
    parameter int FIFO_AW = 11
)(
    input  logic               clk,
    input  logic               rst,

    // bus from spi_slave
    input  logic [11:0]        addr,
    output logic [31:0]        rd_data,             // valid 7 clocks after addr settles
    input  logic               rd_req,
    input  logic               rd_commit,
    input  logic               wr_req,
    input  logic [31:0]        wr_data,
    input  logic               spi_error,
    output logic [31:0]        status_word,
    output logic               irq,

    // ADC front end
    output logic               fe_fall_edge, fe_conj, fe_dc_en, fe_agc_hold,
    input  logic [19:0]        fe_level,
    input  logic [17:0]        fe_gain,
    input  logic [31:0]        fe_rate,
    input  logic               adc_missing,
    input  logic               samp_valid,
    input  logic [47:0]        samp_cnt,

    // measurement tick
    output logic               tic,                 // qualifies samp_valid

    // search
    output logic               acq_start, acq_abort,
    output logic [31:0]        acq_mask,
    output logic signed [7:0]  acq_dopp_first,
    output logic [7:0]         acq_dopp_count,
    output logic [4:0]         acq_n_blk,
    output logic [7:0]         acq_thresh,
    output logic [31:0]        acq_if_inc,
    input  logic               acq_busy, acq_done,
    input  logic [5:0]         acq_prn,
    input  logic [31:0]        acq_found,
    input  logic [47:0]        acq_first_cnt,
    input  logic [2:0]         acq_scale,
    input  logic               res_we,
    input  logic [6:0]         res_waddr,
    input  logic [31:0]        res_wdata,

    // tracking channels
    output logic [N_CH-1:0]    ch_start, ch_stop, ch_upd_clear, ch_upd_set,
    output logic [N_CH-1:0][31:0] ch_carr,
    output logic [N_CH-1:0][31:0] ch_code,
    output logic [N_CH-1:0][31:0] ch_phase0,
    output logic [N_CH-1:0][31:0] ch_start_i,
    output logic [N_CH-1:0][5:0] ch_prn,
    output logic [N_CH-1:0][7:0] ch_spacing,
    input  logic [N_CH-1:0]    ch_running, ch_armed, ch_late,
    input  logic [N_CH-1:0]    snap_valid,
    input  logic [N_CH-1:0][31:0] snap_epoch,
    input  logic [N_CH-1:0][31:0] snap_code,
    input  logic [N_CH-1:0][31:0] snap_cyc,
    input  logic [N_CH-1:0][31:0] snap_frac,

    // dump FIFO
    output logic               fifo_flush,
    output logic [2:0]         dump_shift,
    input  logic [31:0]        fifo_data,
    output logic               fifo_pop,
    input  logic [FIFO_AW:0]   fifo_count,
    input  logic               fifo_overflow
);
    localparam int CW = (N_CH > 1) ? $clog2(N_CH) : 1;
    localparam int LW = FIFO_AW + 1;

    // ---------------------------------------------------------------- address decode
    logic          is_ch, is_tic_ch, is_res;
    logic [CW-1:0] ci, ti;                         // channel index in the two channel windows
    logic          ci_ok, ti_ok;
    logic [11:0]   t_off;

    assign is_res    = (addr[11:7] == 5'b00001);                 // 0x080-0x0FF
    assign is_ch     = (addr[11:8] == 4'h1) && !addr[7];         // 0x100 + 8*ch
    assign ci        = addr[3 +: CW];
    assign ci_ok     = is_ch && ({28'd0, addr[6:3]} < N_CH);
    assign t_off     = addr - 12'h204;                           // 0x204 + 4*ch
    assign is_tic_ch = (addr >= 12'h204) && (addr < 12'h204 + 12'(4*N_CH));
    assign ti        = t_off[2 +: CW];
    assign ti_ok     = is_tic_ch;

    // ---------------------------------------------------------------- registers
    logic [31:0] scratch, tic_period;
    logic [6:0]  irq_en, irq_stat;
    logic [FIFO_AW:0] fifo_thresh;
    logic        ev_tic, ev_acq, ev_ovf, ev_adc, ev_late, ev_spi;     // latched events
    logic        adc_missing_d;
    logic [N_CH-1:0] late_d, start_q;

    assign irq_stat = {ev_spi, ev_late, ev_adc, ev_ovf, ev_acq, ev_tic,
                       (fifo_count >= fifo_thresh) && (fifo_count != 0)};

    // ---------------------------------------------------------------- measurement tick
    logic [31:0] tic_cnt;
    logic        tic_now;
    logic [31:0] tic_seq;
    logic [47:0] tic_samp;
    assign tic = (tic_cnt == 0) && (tic_period != 0);
    assign tic_now = tic && samp_valid;

    always_ff @(posedge clk) begin
        if (rst) begin
            tic_cnt  <= 32'(FS_HZ / 10);
            tic_seq  <= '0;
            tic_samp <= '0;
        end else if (wr_req && addr == 12'h00C) begin
            tic_cnt <= wr_data - 1'b1;
        end else if (samp_valid) begin
            if (tic_cnt == 0) tic_cnt <= tic_period - 1'b1;
            else              tic_cnt <= tic_cnt - 1'b1;
            if (tic) begin
                tic_seq  <= tic_seq + 1'b1;
                tic_samp <= samp_cnt;
            end
        end
    end

    // ---------------------------------------------------------------- writes
    always_ff @(posedge clk) begin
        acq_start    <= 1'b0;
        acq_abort    <= 1'b0;
        fifo_flush   <= 1'b0;
        ch_stop      <= '0;
        ch_upd_clear <= '0;
        ch_upd_set   <= '0;
        start_q      <= '0;
        // the PRN register settles and selects the code generator's start state first
        ch_start     <= start_q;

        if (rst) begin
            ch_start       <= '0;
            scratch        <= '0;
            tic_period     <= 32'(FS_HZ / 10);              // 100 ms
            irq_en         <= '0;
            fifo_thresh    <= LW'(4);
            dump_shift     <= '0;
            {fe_fall_edge, fe_conj, fe_agc_hold} <= '0;
            fe_dc_en       <= 1'b1;
            acq_mask       <= '1;
            acq_dopp_first <= -8'sd20;                      // +-10 kHz
            acq_dopp_count <= 8'd41;
            acq_n_blk      <= 5'(1 << BW);
            acq_thresh     <= 8'd36;                         // 4.5
            acq_if_inc     <= '0;
            for (int i = 0; i < N_CH; i++) begin
                ch_carr[i]    <= '0;
                ch_code[i]    <= '0;
                ch_phase0[i]  <= '0;
                ch_start_i[i] <= '0;
                ch_prn[i]     <= 6'd1;
                ch_spacing[i] <= 8'd128;
            end
        end else if (wr_req) begin
            case (addr)
                12'h004: begin
                    fifo_flush <= wr_data[0];
                    dump_shift <= wr_data[10:8];
                end
                12'h006: irq_en      <= wr_data[6:0];
                12'h007: fifo_thresh <= wr_data[FIFO_AW:0];
                12'h00C: tic_period  <= wr_data;
                12'h00D: {fe_agc_hold, fe_dc_en, fe_conj, fe_fall_edge} <= wr_data[3:0];
                12'h011: scratch     <= wr_data;
                12'h020: begin
                    acq_start <= wr_data[0];
                    acq_abort <= wr_data[1];
                end
                12'h021: acq_mask       <= wr_data;
                12'h022: begin
                    acq_dopp_first <= wr_data[7:0];
                    acq_dopp_count <= wr_data[23:16];
                end
                12'h023: begin
                    acq_n_blk  <= wr_data[4:0];
                    acq_thresh <= wr_data[15:8];
                end
                12'h024: acq_if_inc <= wr_data;
                default: ;
            endcase
            if (ci_ok) begin
                case (addr[2:0])
                    3'd0: begin
                        ch_carr[ci]      <= wr_data;
                        ch_upd_clear[ci] <= 1'b1;
                    end
                    3'd1: begin
                        ch_code[ci]    <= wr_data;
                        ch_upd_set[ci] <= 1'b1;
                    end
                    3'd2: ch_phase0[ci]  <= wr_data;
                    3'd3: ch_start_i[ci] <= wr_data;
                    3'd4: begin
                        if (wr_data[31]) begin
                            ch_prn[ci]     <= wr_data[5:0];
                            ch_spacing[ci] <= wr_data[15:8];
                        end
                        start_q[ci] <= wr_data[31];
                        ch_stop[ci] <= wr_data[30] | wr_data[31];
                    end
                    default: ;
                endcase
            end
        end
    end

    // ---------------------------------------------------------------- latched events (write 1 to clear)
    logic clr_ev;
    assign clr_ev = wr_req && (addr == 12'h005);
    always_ff @(posedge clk) begin
        adc_missing_d <= adc_missing;
        late_d        <= ch_late;
        if (rst) begin
            {ev_spi, ev_late, ev_adc, ev_ovf, ev_acq, ev_tic} <= '0;
        end else begin
            ev_tic  <= tic_now                         | (ev_tic  & ~(clr_ev & wr_data[1]));
            ev_acq  <= acq_done                        | (ev_acq  & ~(clr_ev & wr_data[2]));
            ev_ovf  <= fifo_overflow                   | (ev_ovf  & ~(clr_ev & wr_data[3]));
            ev_adc  <= (adc_missing & ~adc_missing_d)  | (ev_adc  & ~(clr_ev & wr_data[4]));
            ev_late <= (|(ch_late & ~late_d))          | (ev_late & ~(clr_ev & wr_data[5]));
            ev_spi  <= spi_error                       | (ev_spi  & ~(clr_ev & wr_data[6]));
        end
        irq         <= |(irq_stat & irq_en);
        status_word <= {8'hA5, 1'b0, irq_stat, 16'(fifo_count)};
    end

    assign fifo_pop = rd_commit && (addr == 12'h009);

    // ---------------------------------------------------------------- reads (addr is stable for many
    // clocks before the word is taken, so the multiplexers are simply pipelined)
    logic [31:0] res_q, q_glb, q_tic, q_chs;
    logic [15:0] samp_hi;
    logic [31:0] rd_samp;
    ram_sdp #(.AW(7), .W(32)) u_res (
        .clk(clk), .we(res_we), .waddr(res_waddr), .wdata(res_wdata),
        .raddr(addr[6:0]), .rdata(res_q));

    always_ff @(posedge clk) begin
        // reading the low half of the sample counter freezes the high half that belongs to it
        if (rd_req && addr == 12'h00A) samp_hi <= samp_cnt[47:32];

        case (addr)
            12'h000: q_glb <= gps_pkg::ID_WORD;
            12'h001: q_glb <= {16'd0, gps_pkg::VERSION};
            12'h002: q_glb <= {7'd0, IQ, 8'(ADC_W), 4'(AW), 4'(1 << BW), 8'(N_CH)};
            12'h003: q_glb <= 32'(FS_HZ);
            12'h004: q_glb <= {21'd0, dump_shift, 8'd0};
            12'h005: q_glb <= {25'd0, irq_stat};
            12'h006: q_glb <= {25'd0, irq_en};
            12'h007: q_glb <= 32'(fifo_thresh);
            12'h008: q_glb <= 32'(fifo_count);
            12'h009: q_glb <= fifo_data;
            12'h00B: q_glb <= {16'd0, samp_hi};
            12'h00C: q_glb <= tic_period;
            12'h00D: q_glb <= {28'd0, fe_agc_hold, fe_dc_en, fe_conj, fe_fall_edge};
            12'h00E: q_glb <= {12'd0, fe_level};
            12'h00F: q_glb <= {14'd0, fe_gain};
            12'h010: q_glb <= fe_rate;
            12'h011: q_glb <= scratch;
            12'h020: q_glb <= {adc_missing, 22'd0, acq_busy, 2'b00, acq_prn};
            12'h021: q_glb <= acq_mask;
            12'h022: q_glb <= {8'd0, acq_dopp_count, 8'd0, acq_dopp_first};
            12'h023: q_glb <= {16'd0, acq_thresh, 3'd0, acq_n_blk};
            12'h024: q_glb <= acq_if_inc;
            12'h025: q_glb <= acq_found;
            12'h026: q_glb <= acq_first_cnt[31:0];
            12'h027: q_glb <= {16'd0, acq_first_cnt[47:32]};
            12'h028: q_glb <= {29'd0, acq_scale};
            12'h200: q_glb <= tic_seq;
            12'h201: q_glb <= tic_samp[31:0];
            12'h202: q_glb <= {16'd0, tic_samp[47:32]};
            12'h203: q_glb <= 32'(snap_valid);
            default: q_glb <= '0;
        endcase

        case (t_off[1:0])
            2'd0:    q_tic <= snap_epoch[ti];
            2'd1:    q_tic <= snap_code[ti];
            2'd2:    q_tic <= snap_cyc[ti];
            default: q_tic <= snap_frac[ti];
        endcase

        case (addr[2:0])
            3'd0:    q_chs <= ch_carr[ci];
            3'd1:    q_chs <= ch_code[ci];
            3'd2:    q_chs <= ch_phase0[ci];
            3'd3:    q_chs <= ch_start_i[ci];
            3'd4:    q_chs <= {16'd0, ch_spacing[ci], 2'd0, ch_prn[ci]};
            3'd5:    q_chs <= {29'd0, ch_late[ci], ch_armed[ci], ch_running[ci]};
            default: q_chs <= '0;
        endcase

        // the sample counter is captured once per request so that it cannot change during shifting
        if (rd_req)              rd_samp <= samp_cnt[31:0];
        if (addr == 12'h00A)     rd_data <= rd_samp;
        else if (is_res)         rd_data <= res_q;
        else if (ci_ok)          rd_data <= q_chs;
        else if (ti_ok)          rd_data <= q_tic;
        else                     rd_data <= q_glb;
    end
endmodule
