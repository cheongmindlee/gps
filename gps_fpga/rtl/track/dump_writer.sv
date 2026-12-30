// Collects correlator dumps from all channels, packs each one into a 4-word record and stores it in
// one FIFO that the ESP32 drains in bursts.  The FIFO rides out ESP32 scheduling delays: 2048 words
// hold 512 records, i.e. 64 ms with 8 active channels.
//
//   word 0  [31:28] 4'hA   [27:24] channel   [23] new NCO values used   [22] a value was clipped
//           [21:16] record sequence number (mod 64)   [15:0] code period number (mod 65536)
//   word 1  [31:16] I prompt   [15:0] Q prompt        (signed 16 bit)
//   word 2  [31:16] I early    [15:0] Q early
//   word 3  [31:16] I late     [15:0] Q late
//
// Records are written whole or not at all.  A record that does not fit is dropped, `overflow`
// pulses and the sequence number still advances, so the gap is visible in the data itself.
module dump_writer #(
    parameter int N_CH = 8,
    parameter int AW   = 11
)(
    input  logic               clk,
    input  logic               rst,
    input  logic               flush,
    input  logic [2:0]         dump_shift,           // right shift before clipping to 16 bits

    input  logic [N_CH-1:0]    req,
    output logic [N_CH-1:0]    ack,
    // one element per channel; the correlation sums are signed 24-bit numbers
    input  logic [N_CH-1:0][15:0] epoch,
    input  logic [N_CH-1:0]    nco_new,
    input  logic [N_CH-1:0][23:0] ip,
    input  logic [N_CH-1:0][23:0] qp,
    input  logic [N_CH-1:0][23:0] ie,
    input  logic [N_CH-1:0][23:0] qe,
    input  logic [N_CH-1:0][23:0] il,
    input  logic [N_CH-1:0][23:0] ql,

    output logic [31:0]        rd_data,              // word at the read pointer, 0 when empty
    input  logic               rd_pop,
    output logic [AW:0]        count,                // words stored (complete records only)
    output logic               overflow
);
    localparam int CW  = (N_CH > 1) ? $clog2(N_CH) : 1;
    localparam int AW1 = AW + 1;

    // ---------------------------------------------------------------- FIFO
    logic [AW:0]  wptr, wcommit, rptr;
    logic         we;
    logic [31:0]  wdata, q;
    logic         empty, empty_q;

    assign count = wcommit - rptr;
    assign empty = (count == 0);

    ram_sdp #(.AW(AW), .W(32)) u_ram (
        .clk(clk), .we(we), .waddr(wptr[AW-1:0]), .wdata(wdata),
        .raddr(rptr[AW-1:0]), .rdata(q));

    always_ff @(posedge clk) begin
        empty_q <= empty;
        rd_data <= empty_q ? 32'd0 : q;
        if (rst || flush)           rptr <= '0;
        else if (rd_pop && !empty)  rptr <= rptr + 1'b1;
    end

    // ---------------------------------------------------------------- record builder
    typedef enum logic [2:0] {W_SCAN, W_PICK, W_VAL, W_HDR, W_COMMIT, W_DROP} state_t;
    state_t         state;
    logic [CW-1:0]  ch;
    logic [2:0]     k;                               // value index 0..5, then pipeline drain
    logic [5:0]     seq;
    logic [AW:0]    base;
    logic           clipped;

    logic signed [23:0] v_mux, v_q, v_r;             // selected, registered, rounded and shifted
    logic signed [15:0] v_sat;
    logic               v_clip;
    logic [15:0]        hi;

    always_comb begin
        case (k)
            3'd0:    v_mux = ip[ch];
            3'd1:    v_mux = qp[ch];
            3'd2:    v_mux = ie[ch];
            3'd3:    v_mux = qe[ch];
            3'd4:    v_mux = il[ch];
            default: v_mux = ql[ch];
        endcase
        v_clip = (v_r[23:15] != 9'h000) && (v_r[23:15] != 9'h1FF);
        v_sat  = !v_clip ? v_r[15:0] : (v_r[23] ? 16'h8000 : 16'h7FFF);
    end

    logic [CW-1:0] ch_next;
    assign ch_next = (ch == CW'(N_CH-1)) ? '0 : ch + 1'b1;

    logic [AW:0] used;
    assign used = wcommit - rptr;

    always_ff @(posedge clk) begin
        ack      <= '0;
        we       <= 1'b0;
        overflow <= 1'b0;
        v_q      <= v_mux;
        v_r      <= (dump_shift == 0) ? v_q
                                      : (v_q + (24'sd1 <<< (dump_shift - 3'd1))) >>> dump_shift;

        if (rst || flush) begin
            state   <= W_SCAN;
            ch      <= '0;
            k       <= '0;
            seq     <= '0;
            wptr    <= '0;
            wcommit <= '0;
            base    <= '0;
            clipped <= 1'b0;
        end else begin
            case (state)
                W_SCAN: begin
                    k       <= '0;
                    clipped <= 1'b0;
                    if (req[ch] && !ack[ch])
                        state <= (used > AW1'((1 << AW) - 4)) ? W_DROP : W_PICK;
                    else
                        ch <= ch_next;
                end

                W_PICK: begin                        // value k = 0 enters v_q
                    k     <= 3'd1;
                    base  <= wcommit;
                    state <= W_VAL;
                end

                W_VAL: begin                         // v_q holds value k-1, v_r value k-2
                    if (k >= 3'd2) begin
                        clipped <= clipped | v_clip;
                        if (!k[0]) begin
                            hi <= v_sat;
                        end else begin
                            we    <= 1'b1;
                            wptr  <= base + AW1'(k[2:1]);        // words 1, 2, 3
                            wdata <= {hi, v_sat};
                        end
                    end
                    k <= k + 1'b1;
                    if (k == 3'd7) state <= W_HDR;
                end

                W_HDR: begin
                    we    <= 1'b1;
                    wptr  <= base;
                    wdata <= {4'hA, 4'(ch), nco_new[ch], clipped, seq, epoch[ch]};
                    ack[ch] <= 1'b1;
                    seq   <= seq + 1'b1;
                    state <= W_COMMIT;
                end

                W_COMMIT: begin                      // header reaches the RAM on this edge
                    wcommit <= base + AW1'(4);
                    ch      <= ch_next;
                    state   <= W_SCAN;
                end

                default: begin                       // W_DROP
                    ack[ch]  <= 1'b1;
                    seq      <= seq + 1'b1;
                    overflow <= 1'b1;
                    ch       <= ch_next;
                    state    <= W_SCAN;
                end
            endcase
        end
    end
endmodule
