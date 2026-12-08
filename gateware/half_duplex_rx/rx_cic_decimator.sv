`timescale 1ns/1ps

//=============================================================================
// Module: rx_cic_decimator
// Description: Dual-channel 3-stage CIC Decimator (N=3, M=1) running on 30.72 MHz.
//              Supports 48 kHz I2S (rate_select=0: R=320, 2x rate = 96 kHz)
//              and 96 kHz I2S (rate_select=1: R=160, 2x rate = 192 kHz).
//              All 41-bit integrators and combs are split into pipelined 21+20-bit
//              systolic stages (<=21-bit carry chains) for comfortable 30.72 MHz
//              iCE40 UP5K timing closure.
//              DC gain normalized identically to 125/64 (~1.953) for both rates
//              with symmetric saturation to signed 16-bit output.
//=============================================================================

module rx_cic_decimator (
    input  wire               clk_30m,
    input  wire               reset_n,
    input  wire               rate_select,  // 0: R=320 (48 kHz), 1: R=160 (96 kHz)
    input  wire               decim_strobe,
    input  wire signed [15:0] i_in,
    input  wire signed [15:0] q_in,
    output reg  signed [15:0] i_out,
    output reg  signed [15:0] q_out,
    output reg                valid_out
);
    /* Systolic 21+20-bit integrators (41 bits total) */
    reg [20:0] i1_lo, i2_lo, i3_lo;
    reg [19:0] i1_hi, i2_hi, i3_hi;
    reg        i1_c,  i2_c,  i3_c;
    reg        i1_in_hi;

    reg [20:0] q1_lo, q2_lo, q3_lo;
    reg [19:0] q1_hi, q2_hi, q3_hi;
    reg        q1_c,  q2_c,  q3_c;
    reg        q1_in_hi;

    /* Pipelined 21+20-bit combs at decim_strobe rate */
    reg [20:0] i_c0_lo, i_c1_lo, i_c2_lo, i_c3_lo;
    reg [19:0] i_c0_hi, i_c1_hi, i_c2_hi, i_c3_hi;
    reg [20:0] i_d1_lo, i_d2_lo, i_d3_lo;
    reg [19:0] i_d1_hi, i_d2_hi, i_d3_hi;
    reg        i_b1,    i_b2,    i_b3;

    reg [20:0] q_c0_lo, q_c1_lo, q_c2_lo, q_c3_lo;
    reg [19:0] q_c0_hi, q_c1_hi, q_c2_hi, q_c3_hi;
    reg [20:0] q_d1_lo, q_d2_lo, q_d3_lo;
    reg [19:0] q_d1_hi, q_d2_hi, q_d3_hi;
    reg        q_b1,    q_b2,    q_b3;

    reg signed [20:0] i_scaled_r, q_scaled_r;
    reg               comb_s1, comb_s2, comb_s3, comb_s4, comb_s5, comb_s6;

    function automatic signed [15:0] sat16_21b(input signed [20:0] val);
        begin
            if ((&val[20:15]) || (~|val[20:15]))
                sat16_21b = val[15:0];
            else
                sat16_21b = val[20] ? -16'sd32768 : 16'sd32767;
        end
    endfunction

    always @(posedge clk_30m or negedge reset_n) begin
        if (!reset_n) begin
            i1_lo      <= 21'd0; i2_lo <= 21'd0; i3_lo <= 21'd0;
            i1_hi      <= 20'd0; i2_hi <= 20'd0; i3_hi <= 20'd0;
            i1_c       <= 1'b0;  i2_c  <= 1'b0;  i3_c  <= 1'b0;
            i1_in_hi   <= 1'b0;

            q1_lo      <= 21'd0; q2_lo <= 21'd0; q3_lo <= 21'd0;
            q1_hi      <= 20'd0; q2_hi <= 20'd0; q3_hi <= 20'd0;
            q1_c       <= 1'b0;  q2_c  <= 1'b0;  q3_c  <= 1'b0;
            q1_in_hi   <= 1'b0;

            i_c0_lo    <= 21'd0; i_c1_lo <= 21'd0; i_c2_lo <= 21'd0; i_c3_lo <= 21'd0;
            i_c0_hi    <= 20'd0; i_c1_hi <= 20'd0; i_c2_hi <= 20'd0; i_c3_hi <= 20'd0;
            i_d1_lo    <= 21'd0; i_d2_lo <= 21'd0; i_d3_lo <= 21'd0;
            i_d1_hi    <= 20'd0; i_d2_hi <= 20'd0; i_d3_hi <= 20'd0;
            i_b1       <= 1'b0;  i_b2    <= 1'b0;  i_b3    <= 1'b0;

            q_c0_lo    <= 21'd0; q_c1_lo <= 21'd0; q_c2_lo <= 21'd0; q_c3_lo <= 21'd0;
            q_c0_hi    <= 20'd0; q_c1_hi <= 20'd0; q_c2_hi <= 20'd0; q_c3_hi <= 20'd0;
            q_d1_lo    <= 21'd0; q_d2_lo <= 21'd0; q_d3_lo <= 21'd0;
            q_d1_hi    <= 20'd0; q_d2_hi <= 20'd0; q_d3_hi <= 20'd0;
            q_b1       <= 1'b0;  q_b2    <= 1'b0;  q_b3    <= 1'b0;

            i_scaled_r <= 21'sd0;
            q_scaled_r <= 21'sd0;
            comb_s1    <= 1'b0;
            comb_s2    <= 1'b0;
            comb_s3    <= 1'b0;
            comb_s4    <= 1'b0;
            comb_s5    <= 1'b0;
            comb_s6    <= 1'b0;
            i_out      <= 16'sd0;
            q_out      <= 16'sd0;
            valid_out  <= 1'b0;
        end else begin
            /* Continuous 30.72 MHz systolic 21+20-bit integrators */
            {i1_c, i1_lo} <= {1'b0, i1_lo} + {1'b0, {5{i_in[15]}}, i_in};
            i1_in_hi      <= i_in[15];
            i1_hi         <= i1_hi + {20{i1_in_hi}} + {19'd0, i1_c};

            {i2_c, i2_lo} <= {1'b0, i2_lo} + {1'b0, i1_lo};
            i2_hi         <= i2_hi + i1_hi + {19'd0, i2_c};

            {i3_c, i3_lo} <= {1'b0, i3_lo} + {1'b0, i2_lo};
            i3_hi         <= i3_hi + i2_hi + {19'd0, i3_c};

            {q1_c, q1_lo} <= {1'b0, q1_lo} + {1'b0, {5{q_in[15]}}, q_in};
            q1_in_hi      <= q_in[15];
            q1_hi         <= q1_hi + {20{q1_in_hi}} + {19'd0, q1_c};

            {q2_c, q2_lo} <= {1'b0, q2_lo} + {1'b0, q1_lo};
            q2_hi         <= q2_hi + q1_hi + {19'd0, q2_c};

            {q3_c, q3_lo} <= {1'b0, q3_lo} + {1'b0, q2_lo};
            q3_hi         <= q3_hi + q2_hi + {19'd0, q3_c};

            /* Pipelined systolic comb chain triggered by decim_strobe */
            comb_s1   <= decim_strobe;
            comb_s2   <= comb_s1;
            comb_s3   <= comb_s2;
            comb_s4   <= comb_s3;
            comb_s5   <= comb_s4;
            comb_s6   <= comb_s5;
            valid_out <= 1'b0;

            if (decim_strobe) begin
                i_c0_lo <= i3_lo;
                q_c0_lo <= q3_lo;
            end

            if (comb_s1) begin
                i_c0_hi         <= i3_hi;
                q_c0_hi         <= q3_hi;
                {i_b1, i_c1_lo} <= {1'b0, i_c0_lo} - {1'b0, i_d1_lo};
                i_d1_lo         <= i_c0_lo;
                {q_b1, q_c1_lo} <= {1'b0, q_c0_lo} - {1'b0, q_d1_lo};
                q_d1_lo         <= q_c0_lo;
            end

            if (comb_s2) begin
                i_c1_hi         <= i_c0_hi - i_d1_hi - {19'd0, i_b1};
                i_d1_hi         <= i_c0_hi;
                q_c1_hi         <= q_c0_hi - q_d1_hi - {19'd0, q_b1};
                q_d1_hi         <= q_c0_hi;
                {i_b2, i_c2_lo} <= {1'b0, i_c1_lo} - {1'b0, i_d2_lo};
                i_d2_lo         <= i_c1_lo;
                {q_b2, q_c2_lo} <= {1'b0, q_c1_lo} - {1'b0, q_d2_lo};
                q_d2_lo         <= q_c1_lo;
            end

            if (comb_s3) begin
                i_c2_hi         <= i_c1_hi - i_d2_hi - {19'd0, i_b2};
                i_d2_hi         <= i_c1_hi;
                q_c2_hi         <= q_c1_hi - q_d2_hi - {19'd0, q_b2};
                q_d2_hi         <= q_c1_hi;
                {i_b3, i_c3_lo} <= {1'b0, i_c2_lo} - {1'b0, i_d3_lo};
                i_d3_lo         <= i_c2_lo;
                {q_b3, q_c3_lo} <= {1'b0, q_c2_lo} - {1'b0, q_d3_lo};
                q_d3_lo         <= q_c2_lo;
            end

            if (comb_s4) begin
                i_c3_hi <= i_c2_hi - i_d3_hi - {19'd0, i_b3};
                i_d3_hi <= i_c2_hi;
                q_c3_hi <= q_c2_hi - q_d3_hi - {19'd0, q_b3};
                q_d3_hi <= q_c2_hi;
            end

            /* Normalize:
               - rate_select=0 (R=320): (i_c3 + 2^23) >>> 24 = (i_c3_hi + 4) >>> 3
               - rate_select=1 (R=160): (i_c3 + 2^20) >>> 21 = i_c3_hi + i_c3_lo[20] */
            if (comb_s5) begin
                i_scaled_r <= rate_select
                              ? ($signed({i_c3_hi[19], i_c3_hi}) + $signed({20'd0, i_c3_lo[20]}))
                              : (($signed({i_c3_hi[19], i_c3_hi}) + 21'sd4) >>> 3);
                q_scaled_r <= rate_select
                              ? ($signed({q_c3_hi[19], q_c3_hi}) + $signed({20'd0, q_c3_lo[20]}))
                              : (($signed({q_c3_hi[19], q_c3_hi}) + 21'sd4) >>> 3);
            end

            if (comb_s6) begin
                i_out     <= sat16_21b(i_scaled_r);
                q_out     <= sat16_21b(q_scaled_r);
                valid_out <= 1'b1;
            end
        end
    end

endmodule
