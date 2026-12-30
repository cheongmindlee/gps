// DE10-Standard top level of the GPS receiver.  Replaces fft_lab_top: no VGA, no waveform generator,
// no sample editor.
//
// Settings that must match the RF front end are the parameters below.
//
//   GPIO[0]            ADC sample clock (in)
//   GPIO[1  +: ADC_W]  ADC I data (in)
//   GPIO[9  +: ADC_W]  ADC Q data (in)
//   GPIO[26]           ESP32 SPI SCLK  (in)
//   GPIO[27]           ESP32 SPI MOSI  (in)
//   GPIO[28]           ESP32 SPI MISO  (out, high impedance while CS is high)
//   GPIO[29]           ESP32 SPI CS_N  (in)
//   GPIO[30]           interrupt to the ESP32 (out, active high)
//   GPIO[32]           measurement tick, toggles every TIC (out, for a scope)
//
//   KEY[0]   reset
//   LEDR[0]  heartbeat (1 Hz)          LEDR[1]  ADC clock present
//   LEDR[2]  search running            LEDR[3]  correlator FIFO overflowed since reset
//   LEDR[4]  interrupt line            LEDR[9:5] number of channels running
//   HEX1:0   PRN being searched        HEX3:2   satellites found by the last search     (decimal)
module de10_gps_top #(
    parameter int FS_HZ   = 4_000_000,
    parameter int ADC_W   = 1,             // 1 .. 8 with this pin assignment
    parameter int ADC_FMT = 0,             // 0 two's complement / sign bit, 1 sign-magnitude, 2 offset binary
    parameter bit IQ      = 1'b1,
    parameter int N_CH    = 8
)(
    input  logic        CLOCK_50,
    input  logic [3:0]  KEY,
    output logic [9:0]  LEDR,
    output logic [6:0]  HEX0, HEX1, HEX2, HEX3, HEX4, HEX5,
    inout  wire  [35:0] GPIO
);
    // ---------------------------------------------------------------- clock and reset
    logic clk, locked;
    sys_pll u_pll (.refclk(CLOCK_50), .rst(1'b0), .clk_100(clk), .locked(locked));

    logic [2:0]  key_s, lock_s;
    logic [15:0] rst_cnt = '0;
    logic        rst     = 1'b1;
    always_ff @(posedge clk) begin
        key_s  <= {key_s[1:0], KEY[0]};
        lock_s <= {lock_s[1:0], locked};
        if (!key_s[2] || !lock_s[2]) rst_cnt <= '0;
        else if (!rst_cnt[15])       rst_cnt <= rst_cnt + 1'b1;   // 0.3 ms, also debounces the key
        rst <= ~rst_cnt[15];
    end

    // ---------------------------------------------------------------- receiver
    logic            miso, miso_oe, irq, tic_pulse, adc_missing, acq_busy, fifo_overflow;
    logic [5:0]      acq_prn;
    logic [31:0]     acq_found;
    logic [N_CH-1:0] ch_running;

    gps_rx_core #(
        .CLK_HZ(100_000_000), .FS_HZ(FS_HZ), .ADC_W(ADC_W), .ADC_FMT(ADC_FMT), .IQ(IQ), .N_CH(N_CH),
        .TW_FILE("rtl/fft/twiddle_4096x18.hex")
    ) u_rx (
        .clk(clk), .rst(rst),
        .adc_clk(GPIO[0]), .adc_i(GPIO[1 +: ADC_W]), .adc_q(GPIO[9 +: ADC_W]),
        .spi_sclk(GPIO[26]), .spi_mosi(GPIO[27]), .spi_cs_n(GPIO[29]),
        .spi_miso(miso), .spi_miso_oe(miso_oe), .irq(irq),
        .tic_pulse(tic_pulse), .adc_missing(adc_missing),
        .acq_busy(acq_busy), .acq_prn(acq_prn), .acq_found(acq_found),
        .ch_running(ch_running), .fifo_overflow(fifo_overflow));

    logic tic_tgl;
    always_ff @(posedge clk)
        if (rst)            tic_tgl <= 1'b0;
        else if (tic_pulse) tic_tgl <= ~tic_tgl;

    assign GPIO[25:0]  = {26{1'bz}};
    assign GPIO[26]    = 1'bz;
    assign GPIO[27]    = 1'bz;
    assign GPIO[28]    = miso_oe ? miso : 1'bz;
    assign GPIO[29]    = 1'bz;
    assign GPIO[30]    = irq;
    assign GPIO[31]    = 1'bz;
    assign GPIO[32]    = tic_tgl;
    assign GPIO[35:33] = 3'bzzz;

    // ---------------------------------------------------------------- status display
    logic [26:0] beat;
    logic        ovf_seen;
    logic [4:0]  n_run;
    logic [5:0]  n_found;
    always_ff @(posedge clk) begin
        if (rst) begin
            beat     <= '0;
            ovf_seen <= 1'b0;
        end else begin
            beat <= (beat == 27'd99_999_999) ? '0 : beat + 1'b1;
            if (fifo_overflow) ovf_seen <= 1'b1;
        end
    end
    always_comb begin
        n_run = '0;
        for (int i = 0; i < N_CH; i++) n_run = n_run + 5'(ch_running[i]);
        n_found = '0;
        for (int i = 0; i < 32; i++)   n_found = n_found + 6'(acq_found[i]);
    end

    function automatic logic [6:0] hex7(input logic [3:0] v);
        case (v)
            4'd0: hex7 = 7'b1000000;  4'd1: hex7 = 7'b1111001;
            4'd2: hex7 = 7'b0100100;  4'd3: hex7 = 7'b0110000;
            4'd4: hex7 = 7'b0011001;  4'd5: hex7 = 7'b0010010;
            4'd6: hex7 = 7'b0000010;  4'd7: hex7 = 7'b1111000;
            4'd8: hex7 = 7'b0000000;  4'd9: hex7 = 7'b0010000;
            default: hex7 = 7'b1111111;
        endcase
    endfunction

    // registered: display paths are slow and do not need to meet the 100 MHz period in one go
    logic [5:0] d0, d1;
    always_ff @(posedge clk) begin
        LEDR <= {n_run, irq, ovf_seen, acq_busy, ~adc_missing, beat < 27'd50_000_000};
        d0   <= acq_prn;
        d1   <= n_found;
        HEX0 <= hex7(4'(d0 % 6'd10));
        HEX1 <= hex7(4'(d0 / 6'd10));
        HEX2 <= hex7(4'(d1 % 6'd10));
        HEX3 <= hex7(4'(d1 / 6'd10));
    end
    assign HEX4 = 7'h7F;                      // blank (segments are active low)
    assign HEX5 = 7'h7F;
endmodule
