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
//              Uses a 16+16-bit pipelined phase accumulator (max 16-bit carry)
//              and direct 256x8 full-wave nco_sine.mem / nco_cosine.mem LUTs
//              (2 SB_RAM40_4K EBRs in 61.44M SDR, 4 EBRs in 122.88M DDR) with
//              zero quadrant-swap or LFSR dither fabric so 122.88 MSPS DDR
//              places with ample iCE40UP5K LC margin.
//              Note: DITHER_EN is accepted for drop-in compatibility with
//              nco_122m.sv (P=10) and left unused in this P=8 variant.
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
            p_hi        <= p_hi + step_hi_d1 + {15'd0, c_e};
            c_o         <= odd_lo_sum[16];
        end
    end

    /* Direct P = 8 truncation + synchronous BRAM read + output register stage */
    wire [7:0] phase8_even = p_hi_e_d2[15:8];
    wire [7:0] phase8_odd  = p_hi_o[15:8];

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
