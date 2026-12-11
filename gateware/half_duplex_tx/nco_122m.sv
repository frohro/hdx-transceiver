`timescale 1ns/1ps

//=============================================================================
// Module: nco_122m
// Description: Dual-phase (122.88 MSPS effective) polyphase P = 10 quarter-wave
//              NCO running on clk_61m = 61.440 MHz.
//              Accepts standard 30.720 MHz-scaled 32-bit tuning_word from the
//              RP2040 SPI parser so firmware ddc_protocol.h needs zero scaling
//              changes:
//                step_122 = round(tuning_word / 4)
//                step_61  = 2 * step_122
//              Uses a 16+16-bit pipelined phase accumulator (max 16-bit carry),
//              single 256x16 quarter-wave SB_RAM40_4K EBR per phase (1 EBR in
//              61.44 MSPS SDR when odd outputs are unused, 2 EBRs in 122.88M DDR),
//              and optional feedforward 1-LSB phase dithering (DITHER_EN = 1)
//              via a 32-bit Fibonacci LFSR stepped 16 bits/cycle (disjoint
//              8-bit bytes for even and odd phases).
//=============================================================================

module nco_122m #(
    parameter DITHER_EN = 0
) (
    input  wire              clk_61m,
    input  wire              reset_n,
    input  wire [31:0]       tuning_word,
    output reg  signed [7:0] sine_even   = 8'sd0,
    output reg  signed [7:0] cosine_even = 8'sd0,
    output reg  signed [7:0] sine_odd    = 8'sd0,
    output reg  signed [7:0] cosine_odd  = 8'sd0
);
    localparam [31:0] LFSR_SEED = 32'hACE1_1357;

    /* Packed 256x16 quarter-wave LUTs: {sin(k), cos(k)}, theta_k = 2*pi*k/1024 */
    (* ram_style = "block" *) reg [15:0] qw_rom_even [0:255];
    (* ram_style = "block" *) reg [15:0] qw_rom_odd  [0:255];

    initial begin
        $readmemh("nco_qw_256x16.mem", qw_rom_even);
        $readmemh("nco_qw_256x16.mem", qw_rom_odd);
    end

    /* Register and round 30.72 MHz FCW to exact 122.88 MHz phase step (<= 16-bit carries).
       Feedforward pipeline registers are reset-free so nextpnr packs PLBs cleanly while
       accumulator state (step_hi_d1, p_lo, c_e, p_hi, c_o, out_valid) resets cleanly. */
    reg [31:0] fcw_r         = 32'd0;
    reg [15:0] fcw_lo_d1     = 16'd0;
    reg [15:0] fcw_lo_d2     = 16'd0;
    reg [15:0] fcw_hi_d1     = 16'd0;
    reg [15:0] fcw_hi_d2     = 16'd0;
    reg [15:0] rnd_lo_r      = 16'd0;
    reg        rnd_c_r       = 1'b0;
    reg [15:0] rnd_lo_d1     = 16'd0;
    reg [15:0] rnd_hi_r      = 16'd0;
    reg        sat_fcw_lo_r  = 1'b0;
    reg        sat_fcw_hi_r  = 1'b0;
    reg        sat_fcw_d1    = 1'b0;
    reg [31:0] step122_r     = 32'd0;
    reg [15:0] step_hi_d1    = 16'd0;
    reg [15:0] p_lo          = 16'd0;
    reg        c_e           = 1'b0;
    reg [15:0] p_hi          = 16'd0;
    reg [15:0] p_lo_d1       = 16'd0;
    reg        c_o           = 1'b0;
    reg [15:0] p_hi_e_d1     = 16'd0;
    reg [15:0] p_hi_e_d2     = 16'd0;
    reg [15:0] p_hi_o        = 16'd0;
    reg [1:0]  p_lo_e_hi2    = 2'd0;
    reg [1:0]  p_lo_o_hi2    = 2'd0;
    reg [1:0]  p_lo_e_hi2_d1 = 2'd0;
    reg [1:0]  p_lo_o_hi2_d1 = 2'd0;

    wire [16:0] odd_lo_sum = {1'b0, p_lo_d1} + {1'b0, step122_r[15:0]};

    always @(posedge clk_61m) begin
        fcw_r                 <= tuning_word;
        {rnd_c_r, rnd_lo_r}   <= {1'b0, fcw_r[15:0]} + 17'd2;
        fcw_lo_d1             <= fcw_r[15:0];
        fcw_hi_d1             <= fcw_r[31:16];
        sat_fcw_lo_r          <= (&fcw_r[15:2]);
        sat_fcw_hi_r          <= (&fcw_r[31:16]);

        rnd_lo_d1             <= rnd_lo_r;
        rnd_hi_r              <= fcw_hi_d1 + {15'd0, rnd_c_r};
        fcw_lo_d2             <= fcw_lo_d1;
        fcw_hi_d2             <= fcw_hi_d1;
        sat_fcw_d1            <= sat_fcw_lo_r && sat_fcw_hi_r;

        step122_r             <= sat_fcw_d1 ? {2'b00, fcw_hi_d2, fcw_lo_d2[15:2]}
                                            : {2'b00, rnd_hi_r,  rnd_lo_d1[15:2]};
        step_hi_d1            <= step122_r[30:15];

        p_lo_d1       <= p_lo;
        p_lo_e_hi2    <= p_lo_d1[15:14];
        p_lo_o_hi2    <= odd_lo_sum[15:14];
        p_lo_e_hi2_d1 <= p_lo_e_hi2;
        p_lo_o_hi2_d1 <= p_lo_o_hi2;

        p_hi_e_d1 <= p_hi;
        p_hi_e_d2 <= p_hi_e_d1;
        p_hi_o    <= p_hi_e_d1 + step122_r[31:16] + {15'd0, c_o};
    end

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            p_lo <= 16'd0;
            c_e  <= 1'b0;
            p_hi <= 16'd0;
            c_o  <= 1'b0;
        end else begin
            {c_e, p_lo} <= {1'b0, p_lo} + {1'b0, step122_r[14:0], 1'b0};
            p_hi        <= p_hi + step_hi_d1 + {15'd0, c_e};
            c_o         <= odd_lo_sum[16];
        end
    end

    /* Feedforward P = 10 phase truncation + optional depth-1 16-bit/cycle LFSR dither */
    wire [9:0] phase10_even;
    wire [9:0] phase10_odd;

    generate
        if (DITHER_EN != 0) begin : gen_dither
            /* Maximal-length 32-bit LFSR (taps 32, 30, 29, 23; period 2^32-1).
               Because smallest tap index is 22 (>= 16), all 16 unrolled bits per
               clock compute directly in 1 SB_LUT4 level with zero serial chaining. */
            reg  [31:0] lfsr = LFSR_SEED;
            wire [15:0] lfsr_fb;
            genvar b;
            for (b = 0; b < 16; b = b + 1) begin : gen_fb
                assign lfsr_fb[15 - b] = lfsr[31 - b] ^ lfsr[29 - b] ^ lfsr[28 - b] ^ lfsr[22 - b];
            end
            wire [31:0] lfsr_next = {lfsr[15:0], lfsr_fb};
            wire [7:0]  lfsr_mid  = lfsr_next[15:8];

            always @(posedge clk_61m) begin
                lfsr <= lfsr_next;
            end

            wire [8:0] dith_sum_e = {1'b0, p_hi_e_d2[5:0], p_lo_e_hi2_d1} + {1'b0, lfsr[7:0]};
            wire [8:0] dith_sum_o = {1'b0, p_hi_o[5:0],    p_lo_o_hi2_d1} + {1'b0, lfsr_mid[7:0]};

            reg       dith_c_e    = 1'b0;
            reg       dith_c_o    = 1'b0;
            reg       c4_e_r      = 1'b0;
            reg       c8_e_r      = 1'b0;
            reg       c4_o_r      = 1'b0;
            reg       c8_o_r      = 1'b0;
            reg [9:0] p_top10_e_d = 10'd0;
            reg [9:0] p_top10_o_d = 10'd0;
            reg [9:0] phase10_e_r = 10'd0;
            reg [9:0] phase10_o_r = 10'd0;

            wire dith_c4_e = dith_c_e & c4_e_r;
            wire dith_c8_e = dith_c4_e & c8_e_r;
            wire dith_c4_o = dith_c_o & c4_o_r;
            wire dith_c8_o = dith_c4_o & c8_o_r;

            always @(posedge clk_61m) begin
                dith_c_e    <= dith_sum_e[8];
                dith_c_o    <= dith_sum_o[8];
                c4_e_r      <= &p_hi_e_d2[9:6];
                c8_e_r      <= &p_hi_e_d2[13:10];
                c4_o_r      <= &p_hi_o[9:6];
                c8_o_r      <= &p_hi_o[13:10];
                p_top10_e_d <= p_hi_e_d2[15:6];
                p_top10_o_d <= p_hi_o[15:6];

                phase10_e_r[3:0] <= p_top10_e_d[3:0] + {3'd0, dith_c_e};
                phase10_e_r[7:4] <= p_top10_e_d[7:4] + {3'd0, dith_c4_e};
                phase10_e_r[9:8] <= p_top10_e_d[9:8] + {1'd0, dith_c8_e};

                phase10_o_r[3:0] <= p_top10_o_d[3:0] + {3'd0, dith_c_o};
                phase10_o_r[7:4] <= p_top10_o_d[7:4] + {3'd0, dith_c4_o};
                phase10_o_r[9:8] <= p_top10_o_d[9:8] + {1'd0, dith_c8_o};
            end

            assign phase10_even = phase10_e_r;
            assign phase10_odd  = phase10_o_r;
        end else begin : gen_no_dither
            assign phase10_even = p_hi_e_d2[15:6];
            assign phase10_odd  = p_hi_o[15:6];
        end
    endgenerate

    /* Dedicated synchronous reset-free BRAM read -> 1 SB_RAM40_4K per active phase */
    reg [15:0] qw_even_q;
    reg [15:0] qw_odd_q;
    always @(posedge clk_61m) begin
        qw_even_q <= qw_rom_even[phase10_even[7:0]];
        qw_odd_q  <= qw_rom_odd[phase10_odd[7:0]];
    end

    /* Quadrant alignment (reset-free to minimize PLB control sets) */
    reg [1:0] quad_even_d1 = 2'b00;
    reg [1:0] quad_odd_d1  = 2'b00;
    always @(posedge clk_61m) begin
        quad_even_d1 <= phase10_even[9:8];
        quad_odd_d1  <= phase10_odd[9:8];
    end

    /* Single-stage 7-bit quarter-wave swap + conditional 2's-complement negate
       (all LUT entries lie in [0, 127], so sign bit [7] of q0 is always 0) */
    wire [6:0] sin_e_q0 = qw_even_q[14:8];
    wire [6:0] cos_e_q0 = qw_even_q[6:0];
    wire [6:0] sin_o_q0 = qw_odd_q[14:8];
    wire [6:0] cos_o_q0 = qw_odd_q[6:0];

    wire [6:0] sin_e_sel  = quad_even_d1[0] ? cos_e_q0 : sin_e_q0;
    wire [6:0] cos_e_sel  = quad_even_d1[0] ? sin_e_q0 : cos_e_q0;
    wire       neg_sin_e  = quad_even_d1[1];
    wire       neg_cos_e  = quad_even_d1[1] ^ quad_even_d1[0];

    wire [6:0] sin_o_sel  = quad_odd_d1[0] ? cos_o_q0 : sin_o_q0;
    wire [6:0] cos_o_sel  = quad_odd_d1[0] ? sin_o_q0 : cos_o_q0;
    wire       neg_sin_o  = quad_odd_d1[1];
    wire       neg_cos_o  = quad_odd_d1[1] ^ quad_odd_d1[0];

    always @(posedge clk_61m) begin
        sine_even   <= $signed({1'b0, sin_e_sel} ^ {8{neg_sin_e}}) + $signed({7'd0, neg_sin_e});
        cosine_even <= $signed({1'b0, cos_e_sel} ^ {8{neg_cos_e}}) + $signed({7'd0, neg_cos_e});
        sine_odd    <= $signed({1'b0, sin_o_sel} ^ {8{neg_sin_o}}) + $signed({7'd0, neg_sin_o});
        cosine_odd  <= $signed({1'b0, cos_o_sel} ^ {8{neg_cos_o}}) + $signed({7'd0, neg_cos_o});
    end
endmodule
