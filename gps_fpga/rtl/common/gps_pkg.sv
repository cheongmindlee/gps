// Constants shared by the GPS receiver.  Everything the ESP32 firmware needs is mirrored in
// fw_ref/gps_fpga_regs.h.
package gps_pkg;

    localparam logic [31:0] ID_WORD = 32'h47505331;      // "GPS1"
    localparam logic [15:0] VERSION = 16'h0100;

    localparam int SW = 4;       // internal sample width: signed, -7..+7

    // Initial state of the G2 register for PRN 1..32, so that
    //     chip = G1[10] xor G2[10]      with G1 starting at all ones.
    // Equal to (first ten chips of the C/A code, IS-GPS-200 table 3-I) xor 10'h3FF.
    // sim/check_ca.py rebuilds all 32 x 1023 chips from the two-tap definition and compares them.
    function automatic logic [9:0] g2_init(input logic [5:0] prn);
        logic [9:0] first10;
        case (prn)
            6'd1:  first10 = 10'o1440;   6'd2:  first10 = 10'o1620;
            6'd3:  first10 = 10'o1710;   6'd4:  first10 = 10'o1744;
            6'd5:  first10 = 10'o1133;   6'd6:  first10 = 10'o1455;
            6'd7:  first10 = 10'o1131;   6'd8:  first10 = 10'o1454;
            6'd9:  first10 = 10'o1626;   6'd10: first10 = 10'o1504;
            6'd11: first10 = 10'o1642;   6'd12: first10 = 10'o1750;
            6'd13: first10 = 10'o1764;   6'd14: first10 = 10'o1772;
            6'd15: first10 = 10'o1775;   6'd16: first10 = 10'o1776;
            6'd17: first10 = 10'o1156;   6'd18: first10 = 10'o1467;
            6'd19: first10 = 10'o1633;   6'd20: first10 = 10'o1715;
            6'd21: first10 = 10'o1746;   6'd22: first10 = 10'o1763;
            6'd23: first10 = 10'o1063;   6'd24: first10 = 10'o1706;
            6'd25: first10 = 10'o1743;   6'd26: first10 = 10'o1761;
            6'd27: first10 = 10'o1770;   6'd28: first10 = 10'o1774;
            6'd29: first10 = 10'o1127;   6'd30: first10 = 10'o1453;
            6'd31: first10 = 10'o1625;   6'd32: first10 = 10'o1712;
            default: first10 = 10'o1440;
        endcase
        return first10 ^ 10'h3FF;
    endfunction

    // 32-step cosine, amplitude 7.  Index = carrier phase in 1/32 cycle.
    function automatic logic signed [3:0] cos32(input logic [4:0] k);
        case (k)
            5'd0, 5'd1, 5'd31:   cos32 =  4'sd7;
            5'd2, 5'd3, 5'd29, 5'd30: cos32 = 4'sd6;
            5'd4, 5'd28:         cos32 =  4'sd5;
            5'd5, 5'd27:         cos32 =  4'sd4;
            5'd6, 5'd26:         cos32 =  4'sd3;
            5'd7, 5'd25:         cos32 =  4'sd1;
            5'd8, 5'd24:         cos32 =  4'sd0;
            5'd9, 5'd23:         cos32 = -4'sd1;
            5'd10, 5'd22:        cos32 = -4'sd3;
            5'd11, 5'd21:        cos32 = -4'sd4;
            5'd12, 5'd20:        cos32 = -4'sd5;
            5'd13, 5'd14, 5'd18, 5'd19: cos32 = -4'sd6;
            default:             cos32 = -4'sd7;      // 15, 16, 17
        endcase
    endfunction

    function automatic logic signed [3:0] sin32(input logic [4:0] k);
        return cos32(k - 5'd8);
    endfunction

    // carrier phase word (2^32 = one cycle) -> nearest 1/32 cycle
    function automatic logic [4:0] phase32(input logic [31:0] ph);
        logic [5:0] t;
        t = {1'b0, ph[31:27]} + {5'b0, ph[26]};
        return t[4:0];
    endfunction
endpackage
