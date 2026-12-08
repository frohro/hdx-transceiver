`timescale 1ns/1ps

//=============================================================================
// Module: nco
// Description: 32-bit Phase-Accumulating Numerically Controlled Oscillator
//              Upgraded to P = 10 (1024 phase steps) using a single quarter-wave
//              256x16 SB_RAM40_4K EBR packing {sin(k), cos(k)} for k = 0..255
//              (theta_k = 2*pi*k/1024) and optional feedforward 1-LSB phase
//              dithering (DITHER_EN = 1) via an 8-bit/cycle 32-bit LFSR.
//              Preserves original port list, 1-clock latency, and async reset.
//=============================================================================

module nco #(
    parameter DITHER_EN = 0
) (
    input  wire              clk_30m,
    input  wire              reset_n,
    input  wire [31:0]       tuning_word,
    output wire signed [7:0] sine_out,
    output wire signed [7:0] cosine_out
);
    localparam [31:0] LFSR_SEED = 32'hACE1_1357;

    reg [31:0] phase_acc = 32'd0;
    reg [1:0]  quad_d1   = 2'b00;
    reg        out_valid = 1'b0;

    /* Single 256x16 quarter-wave LUT packing {sin_q0[7:0], cos_q0[7:0]} */
    (* ram_style = "block" *) reg [15:0] qw_rom [0:255];
    reg [15:0] qw_q;

    initial begin
        $readmemh("nco_qw_256x16.mem", qw_rom);
    end

    /* Optional 32-bit maximal-length LFSR (taps 32, 22, 2, 1) stepped 8 bits/cycle */
    wire [9:0] phase_10;

    generate
        if (DITHER_EN != 0) begin : gen_dither
            reg [31:0] lfsr = LFSR_SEED;
            reg [31:0] lfsr_next;
            integer    b;

            always @(*) begin
                lfsr_next = lfsr;
                for (b = 0; b < 8; b = b + 1) begin
                    lfsr_next = {lfsr_next[30:0],
                                 lfsr_next[31] ^ lfsr_next[21] ^ lfsr_next[1] ^ lfsr_next[0]};
                end
            end

            always @(posedge clk_30m or negedge reset_n) begin
                if (!reset_n)
                    lfsr <= LFSR_SEED;
                else
                    lfsr <= lfsr_next;
            end

            wire [17:0] phase_dithered = phase_acc[31:14] + {10'd0, lfsr[7:0]};
            assign phase_10 = phase_dithered[17:8];
        end else begin : gen_no_dither
            assign phase_10 = phase_acc[31:22];
        end
    endgenerate

    /* Dedicated synchronous BRAM read with no reset so Yosys infers 1x SB_RAM40_4K */
    always @(posedge clk_30m) begin
        qw_q <= qw_rom[phase_10[7:0]];
    end

    /* Phase accumulator, delayed quadrant, and out_valid reset control */
    always @(posedge clk_30m or negedge reset_n) begin
        if (!reset_n) begin
            phase_acc <= 32'd0;
            quad_d1   <= 2'b00;
            out_valid <= 1'b0;
        end else begin
            phase_acc <= phase_acc + tuning_word;
            quad_d1   <= phase_10[9:8];
            out_valid <= 1'b1;
        end
    end

    /* Quadrant reconstruction + reset output gating (preserves 1-clock latency) */
    wire signed [7:0] sin_q0 = $signed(qw_q[15:8]);
    wire signed [7:0] cos_q0 = $signed(qw_q[7:0]);

    assign sine_out = !out_valid ? 8'sd0 :
                      (quad_d1 == 2'b00) ?  sin_q0 :
                      (quad_d1 == 2'b01) ?  cos_q0 :
                      (quad_d1 == 2'b10) ? -sin_q0 :
                                           -cos_q0;

    assign cosine_out = !out_valid ? 8'sd0 :
                        (quad_d1 == 2'b00) ?  cos_q0 :
                        (quad_d1 == 2'b01) ? -sin_q0 :
                        (quad_d1 == 2'b10) ? -cos_q0 :
                                              sin_q0;
endmodule
