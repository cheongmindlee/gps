// SPI slave (mode 0, MSB first, chip select active low) giving the ESP32 32-bit register access.
//
// Frame:  32-bit header, then any number of 32-bit data words, all while CS is low.
//   header [31]    1 = read, 0 = write
//          [30]    1 = address increments after every word, 0 = fixed address (FIFO)
//          [27:16] word address
//          [15:0]  write: bitwise complement of [31:16].  A frame that fails this check is ignored
//                  and `frame_error` pulses, so a glitch cannot turn data into a stray register write
//                  read: ignored (gives the FPGA time to fetch the first word)
//   While the header is shifted in, MISO carries {8'hA5, irq_status[7:0], fifo_level[15:0]}.
//
// Everything is a multiple of 4 bytes, as ESP32 DMA wants.
//
// SCLK is oversampled by clk (sync_edge), so there is no second clock domain and short glitches
// are ignored.  MISO changes about 5 clk periods after the rising SCLK edge that sampled the previous
// bit; at clk = 100 MHz this supports reads up to about 12 MHz (10 MHz recommended).
//
// A read has side effects (FIFO pop) only when the master clocks the first bit of the word, so words
// that were prefetched but never read are not lost.  A write is executed only when all 32 bits arrived;
// an aborted frame writes nothing.
module spi_slave (
    input  logic        clk,
    input  logic        rst,

    input  logic        sclk,
    input  logic        cs_n,
    input  logic        mosi,
    output logic        miso,
    output logic        miso_oe,

    input  logic [31:0] status_word,

    output logic [11:0] addr,
    output logic        rd_req,          // fetch `addr`; rd_data must be valid RD_LAT clocks later
    input  logic [31:0] rd_data,
    output logic        rd_commit,       // the word at `addr` is really being read
    output logic        wr_req,
    output logic [31:0] wr_data,
    output logic        frame_error
);
    localparam int RD_LAT = 8;

    logic       rise, fall_unused;
    logic [1:0] pins;                    // {cs_n, mosi} aligned with `rise`
    sync_edge #(.W(2)) u_sync (
        .clk(clk), .rst(rst), .ck_i(sclk), .data_i({cs_n, mosi}),
        .rise(rise), .fall(fall_unused), .data_o(pins));

    logic        sel, cs_d;
    logic        wr_ok;
    logic [4:0]  bitc;
    logic        in_hdr;
    logic        is_read, inc;
    logic [30:0] rx;
    logic [31:0] tx, word;
    logic [3:0]  lat;
    logic        bump;                   // address moves on after the current word

    assign miso    = tx[31];
    assign miso_oe = sel;

    always_ff @(posedge clk) begin
        rd_req    <= 1'b0;
        rd_commit <= 1'b0;
        wr_req    <= 1'b0;
        bump      <= 1'b0;
        frame_error <= 1'b0;
        cs_d      <= pins[1];
        if (rst)                  sel <= 1'b0;
        else if (pins[1] == cs_d) sel <= ~pins[1];     // same glitch filter as SCLK

        if (rst) begin
            wr_ok   <= 1'b0;
            bitc    <= '0;
            in_hdr  <= 1'b1;
            is_read <= 1'b0;
            inc     <= 1'b0;
            addr    <= '0;
            tx      <= '0;
            lat     <= '0;
            rx      <= '0;
        end else begin
            // read pipeline: capture the fetched word RD_LAT clocks after the request
            if (rd_req)        lat <= 4'(RD_LAT);
            else if (lat != 0) lat <= lat - 1'b1;
            if (lat == 4'd1)   word <= rd_data;

            // commit -> let the target pop / step the address -> fetch the next word
            if (bump) begin
                if (inc) addr <= addr + 1'b1;
                if (is_read) rd_req <= 1'b1;
            end

            if (!sel) begin
                bitc   <= '0;
                in_hdr <= 1'b1;
                lat    <= '0;
                tx     <= status_word;
            end else if (rise) begin
                bitc <= bitc + 1'b1;
                rx   <= {rx[29:0], pins[0]};
                tx   <= {tx[30:0], 1'b0};

                if (in_hdr) begin
                    if (bitc == 5'd15) begin
                        is_read <= rx[14];
                        inc     <= rx[13];
                        addr    <= {rx[10:0], pins[0]};
                        rd_req  <= rx[14];
                    end
                    if (bitc == 5'd31) begin
                        in_hdr <= 1'b0;
                        tx     <= is_read ? word : 32'd0;
                        // rx[30:15] = header [31:16], {rx[14:0], mosi} = header [15:0]
                        wr_ok       <= ({rx[14:0], pins[0]} == ~rx[30:15]);
                        frame_error <= !is_read && ({rx[14:0], pins[0]} != ~rx[30:15]);
                    end
                end else begin
                    if (is_read) begin
                        if (bitc == 5'd0) begin
                            rd_commit <= 1'b1;
                            bump      <= 1'b1;
                        end
                        if (bitc == 5'd31) tx <= word;
                    end else if (bitc == 5'd31 && wr_ok) begin
                        wr_req  <= 1'b1;
                        wr_data <= {rx[30:0], pins[0]};
                        bump    <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
