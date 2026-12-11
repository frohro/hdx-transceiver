`timescale 1ns/1ps

//=============================================================================
// Module: nco_122m (P = 8 Full-Wave Variant)
// Description: Dual-phase (122.88 MSPS effective) polyphase P = 8 full-wave
//              NCO running on clk_61m = 61.440 MHz.
//              Accepts standard 30.720 MHz-scaled 32-bit tuning_word from the
//              RP2040 SPI parser so firmware ddc_protocol.h needs zero scaling
//              changes:
//                step_122 = round(tuning_word / 4)
//                step_61  = 2 * step_122
//              Uses a 16+16-bit pipelined phase accumulator (max 16-bit carry),
//              direct 256x8 full-wave nco_sine.mem / nco_cosine.mem LUTs
//              (2 SB_RAM40_4K EBRs in 61.44M SDR, 4 EBRs in 122.88M DDR), and
//              optional feedforward 4-bit phase dithering (DITHER_EN = 1) via a
//              20-bit Fibonacci LFSR (taps 20, 17, stepped 8 bits/clk) with
//              carry-free LUT4 carry-out and lookahead increment so 122.88 MSPS
//              DDR + dither fits comfortably inside iCE40UP5K-SG48.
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
    localparam [19:0] LFSR_SEED = 20'hACE15;

    /* Direct 256x8 full-wave LUTs (theta_k = 2*pi*k/256, scaled by 127) */
    (* ram_style = "block" *) reg signed [7:0] sin_rom_even [0:255];
    (* ram_style = "block" *) reg signed [7:0] cos_rom_even [0:255];
    (* ram_style = "block" *) reg signed [7:0] sin_rom_odd  [0:255];
    (* ram_style = "block" *) reg signed [7:0] cos_rom_odd  [0:255];

    initial begin
        $readmemh("nco_sine.mem",   sin_rom_even);
        $readmemh("nco_cosine.mem", cos_rom_even);
        $readmemh("nco_sine.mem",   sin_rom_odd);
        $readmemh("nco_cosine.mem", cos_rom_odd);
    end

    /* Register and round 30.72 MHz FCW to exact 122.88 MHz phase step (<= 16-bit carries).
       Feedforward pipeline registers are reset-free so nextpnr packs PLBs cleanly while
       accumulator state (p_lo, c_e, p_hi, c_o) resets cleanly. */
    reg [31:0] fcw_r      = 32'd0;
    reg [15:0] fcw_hi_d1  = 16'd0;
    reg [13:0] rnd_lo_r   = 14'd0;
    reg        rnd_c_r    = 1'b0;
    reg        sat_r      = 1'b0;
    reg [29:0] step122_q  = 30'd0;
    wire [31:0] step122_r = {2'b00, step122_q};
    reg [14:0] step_hi_d1 = 15'd0;
    reg [15:0] p_lo       = 16'd0;
    reg        c_e        = 1'b0;
    reg [15:0] p_hi       = 16'd0;
    reg [15:0] p_lo_d1    = 16'd0;
    reg        c_o        = 1'b0;
    reg [15:0] p_hi_e_d1  = 16'd0;
    reg [15:0] p_hi_e_d2  = 16'd0;
    reg [15:0] p_hi_o     = 16'd0;

    wire [16:0] odd_lo_sum = {1'b0, p_lo_d1} + {1'b0, step122_r[15:0]};

    always @(posedge clk_61m) begin
        fcw_r               <= tuning_word;
        fcw_hi_d1           <= fcw_r[31:16];
        {rnd_c_r, rnd_lo_r} <= {1'b0, fcw_r[15:2]} + {14'd0, fcw_r[1]};
        sat_r               <= (&fcw_r[31:2]);

        step122_q[13:0]     <= sat_r ? 14'h3FFF : rnd_lo_r;
        step122_q[29:14]    <= sat_r ? 16'hFFFF : (fcw_hi_d1 + {15'd0, rnd_c_r});
        step_hi_d1          <= step122_q[29:15];

        p_lo_d1   <= p_lo;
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
            p_hi        <= p_hi + {1'b0, step_hi_d1} + {15'd0, c_e};
            c_o         <= odd_lo_sum[16];
        end
    end

    /* Feedforward P = 8 phase truncation + optional 4-bit LFSR phase dither.
       Uses a 20-bit 2-tap Fibonacci LFSR (taps 20, 17, period 2^20-1) stepped
       8 bits/cycle (disjoint 4-bit nibbles for even/odd) plus zero-carry LUT4
       carry-out and lookahead increment so nextpnr adds zero carry chains. */
    wire [7:0] phase8_even;
    wire [7:0] phase8_odd;

    generate
        if (DITHER_EN != 0) begin : gen_dither
            reg  [19:0] lfsr = LFSR_SEED;
            wire [7:0]  lfsr_fb;
            genvar b;
            for (b = 0; b < 8; b = b + 1) begin : gen_fb
                assign lfsr_fb[7 - b] = lfsr[19 - b] ^ lfsr[16 - b];
            end
            wire [19:0] lfsr_next = {lfsr[11:0], lfsr_fb};
            wire [3:0]  lfsr_odd  = lfsr_next[7:4];

            always @(posedge clk_61m) begin
                lfsr <= lfsr_next;
            end

            wire dith_c_lo_e   = (p_hi_e_d2[5] & lfsr[1]) | ((p_hi_e_d2[5] | lfsr[1]) & (p_hi_e_d2[4] & lfsr[0]));
            wire dith_g_hi_e   = (p_hi_e_d2[7] & lfsr[3]) | ((p_hi_e_d2[7] | lfsr[3]) & (p_hi_e_d2[6] & lfsr[2]));
            wire dith_p_hi_e   = (p_hi_e_d2[7] | lfsr[3]) & (p_hi_e_d2[6] | lfsr[2]);
            wire dith_c_comb_e = dith_g_hi_e | (dith_p_hi_e & dith_c_lo_e);

            wire dith_c_lo_o   = (p_hi_o[5] & lfsr_odd[1]) | ((p_hi_o[5] | lfsr_odd[1]) & (p_hi_o[4] & lfsr_odd[0]));
            wire dith_g_hi_o   = (p_hi_o[7] & lfsr_odd[3]) | ((p_hi_o[7] | lfsr_odd[3]) & (p_hi_o[6] & lfsr_odd[2]));
            wire dith_p_hi_o   = (p_hi_o[7] | lfsr_odd[3]) & (p_hi_o[6] | lfsr_odd[2]);
            wire dith_c_comb_o = dith_g_hi_o | (dith_p_hi_o & dith_c_lo_o);

            reg       dith_c_e   = 1'b0, dith_c_o   = 1'b0;
            reg       g02_e      = 1'b0, g02_o      = 1'b0;
            reg       g34_e      = 1'b0, g34_o      = 1'b0;
            reg       g35_e      = 1'b0, g35_o      = 1'b0;
            reg       g36_e      = 1'b0, g36_o      = 1'b0;
            reg [7:0] p_top8_e_d = 8'd0, p_top8_o_d = 8'd0;
            reg [7:0] phase8_e_r = 8'd0, phase8_o_r = 8'd0;

            always @(posedge clk_61m) begin
                dith_c_e   <= dith_c_comb_e;
                dith_c_o   <= dith_c_comb_o;
                g02_e      <= &p_hi_e_d2[10:8];
                g34_e      <= &p_hi_e_d2[12:11];
                g35_e      <= &p_hi_e_d2[13:11];
                g36_e      <= &p_hi_e_d2[14:11];
                p_top8_e_d <= p_hi_e_d2[15:8];

                g02_o      <= &p_hi_o[10:8];
                g34_o      <= &p_hi_o[12:11];
                g35_o      <= &p_hi_o[13:11];
                g36_o      <= &p_hi_o[14:11];
                p_top8_o_d <= p_hi_o[15:8];

                phase8_e_r[0] <= p_top8_e_d[0] ^  dith_c_e;
                phase8_e_r[1] <= p_top8_e_d[1] ^ (dith_c_e & p_top8_e_d[0]);
                phase8_e_r[2] <= p_top8_e_d[2] ^ (dith_c_e & p_top8_e_d[1] & p_top8_e_d[0]);
                phase8_e_r[3] <= p_top8_e_d[3] ^ (dith_c_e & g02_e);
                phase8_e_r[4] <= p_top8_e_d[4] ^ (dith_c_e & g02_e & p_top8_e_d[3]);
                phase8_e_r[5] <= p_top8_e_d[5] ^ (dith_c_e & g02_e & g34_e);
                phase8_e_r[6] <= p_top8_e_d[6] ^ (dith_c_e & g02_e & g35_e);
                phase8_e_r[7] <= p_top8_e_d[7] ^ (dith_c_e & g02_e & g36_e);

                phase8_o_r[0] <= p_top8_o_d[0] ^  dith_c_o;
                phase8_o_r[1] <= p_top8_o_d[1] ^ (dith_c_o & p_top8_o_d[0]);
                phase8_o_r[2] <= p_top8_o_d[2] ^ (dith_c_o & p_top8_o_d[1] & p_top8_o_d[0]);
                phase8_o_r[3] <= p_top8_o_d[3] ^ (dith_c_o & g02_o);
                phase8_o_r[4] <= p_top8_o_d[4] ^ (dith_c_o & g02_o & p_top8_o_d[3]);
                phase8_o_r[5] <= p_top8_o_d[5] ^ (dith_c_o & g02_o & g34_o);
                phase8_o_r[6] <= p_top8_o_d[6] ^ (dith_c_o & g02_o & g35_o);
                phase8_o_r[7] <= p_top8_o_d[7] ^ (dith_c_o & g02_o & g36_o);
            end

            assign phase8_even = phase8_e_r;
            assign phase8_odd  = phase8_o_r;
        end else begin : gen_no_dither
            assign phase8_even = p_hi_e_d2[15:8];
            assign phase8_odd  = p_hi_o[15:8];
        end
    endgenerate

    /* Synchronous reset-free BRAM read -> 4x SB_RAM40_4K (DDR) / 2x SB_RAM40_4K (SDR) */
    reg signed [7:0] sin_e_q = 8'sd0;
    reg signed [7:0] cos_e_q = 8'sd0;
    reg signed [7:0] sin_o_q = 8'sd0;
    reg signed [7:0] cos_o_q = 8'sd0;

    always @(posedge clk_61m) begin
        sin_e_q <= sin_rom_even[phase8_even];
        cos_e_q <= cos_rom_even[phase8_even];
        sin_o_q <= sin_rom_odd[phase8_odd];
        cos_o_q <= cos_rom_odd[phase8_odd];

        sine_even   <= sin_e_q;
        cosine_even <= cos_e_q;
        sine_odd    <= sin_o_q;
        cosine_odd  <= cos_o_q;
    end
endmodule
