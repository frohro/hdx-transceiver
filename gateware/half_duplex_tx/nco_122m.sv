`timescale 1ns/1ps

//=============================================================================
// Module: nco_122m
// Description: Dual-phase (122.88 MSPS effective) polyphase NCO running on
//              clk_61m = 61.440 MHz.
//              Accepts standard 30.720 MHz-scaled 32-bit tuning_word from the
//              RP2040 SPI parser so firmware ddc_protocol.h needs zero scaling
//              changes:
//                step_122 = round(tuning_word / 4)
//                step_61  = 2 * step_122
//              Uses a 16+16-bit pipelined phase accumulator so the maximum carry
//              chain is 16 bits, closing >100 MHz easily on iCE40UP5K.
//=============================================================================

module nco_122m (
    input  wire              clk_61m,
    input  wire              reset_n,
    input  wire [31:0]       tuning_word,
    output reg  signed [7:0] sine_even,
    output reg  signed [7:0] cosine_even,
    output reg  signed [7:0] sine_odd,
    output reg  signed [7:0] cosine_odd
);
    reg signed [7:0] sine_rom_even   [0:255];
    reg signed [7:0] cosine_rom_even [0:255];
    reg signed [7:0] sine_rom_odd    [0:255];
    reg signed [7:0] cosine_rom_odd  [0:255];

    initial begin
        $readmemh("nco_sine.mem", sine_rom_even);
        $readmemh("nco_cosine.mem", cosine_rom_even);
        $readmemh("nco_sine.mem", sine_rom_odd);
        $readmemh("nco_cosine.mem", cosine_rom_odd);
    end

    /* Register and round 30.72 MHz FCW to exact 122.88 MHz phase step (<= 16-bit carries) */
    reg [31:0] fcw_r;
    reg [15:0] fcw_lo_d1;
    reg [15:0] fcw_lo_d2;
    reg [15:0] fcw_hi_d1;
    reg [15:0] fcw_hi_d2;
    reg [15:0] rnd_lo_r;
    reg        rnd_c_r;
    reg [15:0] rnd_lo_d1;
    reg [15:0] rnd_hi_r;
    reg        sat_fcw_lo_r;
    reg        sat_fcw_hi_r;
    reg        sat_fcw_d1;
    reg [31:0] step122_r;
    reg [15:0] p_lo;
    reg        c_e;
    reg [15:0] p_hi;
    reg [15:0] p_lo_d1;
    reg        c_o;
    reg [15:0] p_hi_e_d1;
    reg [15:0] p_hi_e_d2;
    reg [15:0] p_hi_o;

    wire [16:0] odd_lo_sum = {1'b0, p_lo_d1} + {1'b0, step122_r[15:0]};

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            fcw_r       <= 32'd0;
            fcw_lo_d1   <= 16'd0;
            fcw_lo_d2   <= 16'd0;
            fcw_hi_d1   <= 16'd0;
            fcw_hi_d2   <= 16'd0;
            rnd_lo_r    <= 16'd0;
            rnd_c_r     <= 1'b0;
            rnd_lo_d1   <= 16'd0;
            rnd_hi_r    <= 16'd0;
            sat_fcw_lo_r <= 1'b0;
            sat_fcw_hi_r <= 1'b0;
            sat_fcw_d1   <= 1'b0;
            step122_r   <= 32'd0;
            p_lo        <= 16'd0;
            c_e         <= 1'b0;
            p_hi        <= 16'd0;
            p_lo_d1     <= 16'd0;
            c_o         <= 1'b0;
            p_hi_e_d1   <= 16'd0;
            p_hi_e_d2   <= 16'd0;
            p_hi_o      <= 16'd0;
            sine_even   <= 8'sd0;
            cosine_even <= 8'sd0;
            sine_odd    <= 8'sd0;
            cosine_odd  <= 8'sd0;
        end else begin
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

            /* Stage 0: Low 16-bit accumulation of even phase (+2*step_122) */
            {c_e, p_lo} <= {1'b0, p_lo} + {1'b0, step122_r[14:0], 1'b0};

            /* Stage 1: High 16-bit even accumulation + pipeline low half */
            p_hi    <= p_hi + step122_r[30:15] + {15'd0, c_e};
            p_lo_d1 <= p_lo;

            /* Stage 2: Carry of odd phase (even + 1*step_122) low 16 bits */
            c_o       <= odd_lo_sum[16];
            p_hi_e_d1 <= p_hi;

            /* Stage 3: High 16 bits of even and odd phases, time-aligned */
            p_hi_e_d2 <= p_hi_e_d1;
            p_hi_o    <= p_hi_e_d1 + step122_r[31:16] + {15'd0, c_o};

            /* Stage 4: Registered LUT lookup for even (2k) and odd (2k+1) */
            sine_even   <= sine_rom_even[p_hi_e_d2[15:8]];
            cosine_even <= cosine_rom_even[p_hi_e_d2[15:8]];
            sine_odd    <= sine_rom_odd[p_hi_o[15:8]];
            cosine_odd  <= cosine_rom_odd[p_hi_o[15:8]];
        end
    end
endmodule
