// -----------------------------------------------------------------------------
// twiddle_pkg.sv  -  integer-only twiddle-factor generator (elaboration time)
//
// Same API and same results as the original package:
//     tw_cos(k, N, DATA_WIDTH)  /  tw_sin(k, N, DATA_WIDTH)
//   -> k-th twiddle of an N-point FFT as a Q1.(DATA_WIDTH-1) word, floor-truncated
//      and clamped to the largest positive value.
//   Valid for 0 <= k < N/2, N a power of two >= 4, DATA_WIDTH <= 32.
//
// What changed compared with the original, and why:
//   1. THE FIX.  tw_cos / tw_sin now evaluate the sine/cosine series unconditionally and
//      pick the result afterwards (k = 0 and k = N/4 still return exactly 1 / 0).  The
//      original called the series only in the 'else' branch.  Verilator 5.020 aborts with
//      "internal fault" on that pattern whenever the ROM-initialisation loop is short enough
//      for it to unroll (original: N = 4 and, depending on the surrounding design, N = 8;
//      with a lighter series alone the crash moves up to N = 32), so the N = 8 design could
//      not be simulated.  The values returned are identical.
//   2. pi is a constant.  The original re-ran the Machin-formula series (2 x 39 iterations)
//      inside EVERY call.  The result is floor(pi * 2^30) = 3373259426;
//      tools/check_twiddle.py re-derives it.
//   3. The Taylor loops run 20 terms instead of 39.  For theta < pi/2 the term sequence is
//      already exactly 0 from the 15th term on (integer division), so the tables are
//      bit-for-bit what the 39-term loops produced (checked for N = 4..4096, DATA_WIDTH 4..32).
// -----------------------------------------------------------------------------
package twiddle_pkg;

    // All arithmetic is integer-only (no real types, no $sin/$cos), so it can
    // be evaluated at elaboration time.
    localparam longint SCALE     = 64'd1 << 30;        // working scale for sin/cos
    localparam longint PI_SCALED = 64'd3373259426;     // floor(pi * 2^30)

    function longint pi_scaled();
        pi_scaled = PI_SCALED;
    endfunction

    // cos(theta) * SCALE for 0 <= theta < pi/2 (theta scaled by SCALE)
    function longint cos_taylor(input longint theta);
        longint pw, sum, sgn;
        begin
            pw  = SCALE;
            sum = SCALE;
            sgn = 1;
            for (int j = 1; j < 20; j++) begin
                pw = (pw * theta / SCALE) / j;
                if (j % 2 == 0) begin
                    sgn = -sgn;
                    sum = sum + sgn * pw;
                end
            end
            cos_taylor = sum;
        end
    endfunction

    // sin(theta) * SCALE for 0 <= theta < pi/2 (theta scaled by SCALE)
    function longint sin_taylor(input longint theta);
        longint pw, sum, sgn;
        begin
            pw  = SCALE;
            sum = 0;
            sgn = 1;
            for (int j = 1; j < 20; j++) begin
                pw = (pw * theta / SCALE) / j;
                if (j % 2 == 1) begin
                    sum = sum + sgn * pw;
                    sgn = -sgn;
                end
            end
            sin_taylor = sum;
        end
    endfunction

    // Twiddle k of an N-point FFT, as a DATA_WIDTH-bit Q1.(DATA_WIDTH-1) word,
    // truncated (floor) and clamped to the largest positive value.
    function longint tw_cos(input int k, input int N, input int DATA_WIDTH);
        longint kk, theta, cs, c, v, vmax;
        begin
            kk    = (k <= N/4) ? k : (N/2 - k);
            theta = (PI_SCALED * 2 * kk) / N;
            cs = cos_taylor(theta);            // always evaluated - see header note
            if (kk == 0)        c = SCALE;
            else if (kk == N/4) c = 0;
            else                c = cs;
            if (k > N/4) c = -c;
            v    = (c <<< (DATA_WIDTH - 1)) >>> 30;
            vmax = (64'd1 << (DATA_WIDTH - 1)) - 1;
            tw_cos = (v > vmax) ? vmax : v;
        end
    endfunction

    function longint tw_sin(input int k, input int N, input int DATA_WIDTH);
        longint kk, theta, sn, s, v, vmax;
        begin
            kk    = (k <= N/4) ? k : (N/2 - k);
            theta = (PI_SCALED * 2 * kk) / N;
            sn = sin_taylor(theta);            // always evaluated - see header note
            if (kk == 0)        s = 0;
            else if (kk == N/4) s = SCALE;
            else                s = sn;
            v    = (s <<< (DATA_WIDTH - 1)) >>> 30;
            vmax = (64'd1 << (DATA_WIDTH - 1)) - 1;
            tw_sin = (v > vmax) ? vmax : v;
        end
    endfunction

endpackage
