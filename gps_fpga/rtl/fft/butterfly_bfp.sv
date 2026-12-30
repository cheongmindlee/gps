// Radix-2 butterfly with block-floating-point output scaling.  Replaces ButterflySwitch +
// ComplexMultiplication + ComplexAdder and keeps their 5-clock latency, so the AGU is unchanged.
//
//   X = (A + W*B) / 2^shift        Y = (A - W*B) / 2^shift
//
// Differences from the original pair:
//   * W*B is kept one bit wider than the data.  |Re(W*B)| can reach sqrt(2)*max|B|, which wrapped
//     around in the original when B was near full scale.
//   * W*B is rounded, not truncated.  Truncation adds -0.5 LSB per stage, which piles up in bin 0.
//   * The sum is shifted right by 0, 1 or 2 bits (round half to even, so no DC bias) and
//     saturated.  `shift` is chosen once per FFT stage by fft_bfp and must stay constant while a
//     stage is in flight.
module butterfly_bfp #(
    parameter int DW = 18
)(
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 valid_in,
    input  logic [1:0]           shift,

    input  logic signed [DW-1:0] A_real, A_imag,
    input  logic signed [DW-1:0] B_real, B_imag,
    input  logic signed [DW-1:0] W_real, W_imag,

    output logic signed [DW-1:0] X_real, X_imag,
    output logic signed [DW-1:0] Y_real, Y_imag,
    output logic                 valid_output
);
    localparam int PW  = 2*DW;
    localparam int PW1 = PW + 1;
    localparam int XW  = DW + 2;

    // stage 1: products
    logic signed [PW-1:0] m_rr, m_ii, m_ri, m_ir;
    // stage 2: complex sum
    logic signed [PW:0]   s_re, s_im;
    // stage 3: rounded to DW+1 bits
    logic signed [DW:0]   wb_re, wb_im;
    // stage 4: butterfly sums, DW+2 bits
    logic signed [DW+1:0] xr4, xi4, yr4, yi4;
    // A delayed to stage 3
    logic signed [DW-1:0] ar [0:2];
    logic signed [DW-1:0] ai [0:2];
    logic [4:0]           v;

    localparam logic signed [PW:0] HALF = PW1'(1) <<< (DW-2);

    logic signed [PW:0] r_re, r_im;
    assign r_re = s_re + HALF;
    assign r_im = s_im + HALF;

    // shift right by s with round-half-to-even, then saturate to DW bits
    function automatic logic signed [DW-1:0] scale(input logic signed [DW+1:0] x,
                                                   input logic [1:0] s);
        logic signed [DW+1:0] t;
        logic                 inc;
        case (s)
            2'd0:    begin t = x;       inc = 1'b0;                 end
            2'd1:    begin t = x >>> 1; inc = x[0] & x[1];          end
            default: begin t = x >>> 2; inc = x[1] & (x[0] | x[2]); end
        endcase
        t = t + $signed({{(DW+1){1'b0}}, inc});
        if (t[DW+1:DW-1] == 3'b000 || t[DW+1:DW-1] == 3'b111)
            return t[DW-1:0];
        else
            return t[DW+1] ? {1'b1, {(DW-1){1'b0}}} : {1'b0, {(DW-1){1'b1}}};
    endfunction

    always_ff @(posedge clk) begin
        m_rr <= B_real * W_real;
        m_ii <= B_imag * W_imag;
        m_ri <= B_real * W_imag;
        m_ir <= B_imag * W_real;

        s_re <= m_rr - m_ii;
        s_im <= m_ri + m_ir;

        wb_re <= r_re[PW-1:DW-1];
        wb_im <= r_im[PW-1:DW-1];

        ar[0] <= A_real;  ar[1] <= ar[0];  ar[2] <= ar[1];
        ai[0] <= A_imag;  ai[1] <= ai[0];  ai[2] <= ai[1];

        xr4 <= XW'(ar[2]) + XW'(wb_re);
        xi4 <= XW'(ai[2]) + XW'(wb_im);
        yr4 <= XW'(ar[2]) - XW'(wb_re);
        yi4 <= XW'(ai[2]) - XW'(wb_im);

        X_real <= scale(xr4, shift);
        X_imag <= scale(xi4, shift);
        Y_real <= scale(yr4, shift);
        Y_imag <= scale(yi4, shift);

        if (rst) v <= '0;
        else     v <= {v[3:0], valid_in};
    end

    assign valid_output = v[4];
endmodule
