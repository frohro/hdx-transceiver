`timescale 1ns/1ps

//=============================================================================
// Module: tx_upconverter_122m
// Description: Pipelined 61.44 MHz dual-sample-per-cycle quadrature upconverter
//              feeding 122.88 MSPS SB_IO DDR DAC outputs.
//              DSP budget: 6x SB_MAC16 (2x pre-mixer TX_GAIN, 4x parallel even/odd
//              quadrature mixers), leaving 1x SB_MAC16 in TX FIR (7/8 total).
//              Includes monotonic 2x linear baseband interpolation (30.72 ->
//              61.44 MSPS) so the baseband zero-order-hold image around 30.72 MHz
//              is suppressed cleanly.
//=============================================================================

module tx_upconverter_122m (
    input  wire               clk_61m,
    input  wire               ce_30m,
    input  wire               reset_n,
    input  wire               tx_enable,
    input  wire [1:0]         tx_mode,      // 0: IQ, 1: CW, 2: TONE
    input  wire               cw_key,
    input  wire [7:0]         tx_gain,
    input  wire signed [15:0] i_baseband,   // updates at 30.72 MSPS (on ce_30m)
    input  wire signed [15:0] q_baseband,
    input  wire signed [7:0]  cos_even,
    input  wire signed [7:0]  sin_even,
    input  wire signed [7:0]  cos_odd,
    input  wire signed [7:0]  sin_odd,
    output reg  [7:0]         dac_even_out,
    output reg  [7:0]         dac_odd_out,
    output reg                rf_active
);
    /* ~2.54 ms CW ramp ticked at 30.72 MHz rate (255 * 306 cycles = 17 * 18) */
    reg       cw_mode_r;
    reg       cw_key_r;
    reg       cw_idle_r;
    reg [4:0] cw_pre;
    reg [4:0] cw_cnt;
    reg       cw_pre_zero_r;
    reg       cw_cnt_zero_r;
    reg       cw_tick_zero_r;
    reg       cw_env_max_r;
    reg       cw_env_min_r;
    reg       cw_step_up_r;
    reg       cw_step_down_r;
    reg [7:0] cw_env;

    reg       rf_active_pre;

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            cw_mode_r      <= 1'b0;
            cw_key_r       <= 1'b0;
            cw_idle_r      <= 1'b0;
            cw_pre         <= 5'd16;
            cw_cnt         <= 5'd17;
            cw_pre_zero_r  <= 1'b0;
            cw_cnt_zero_r  <= 1'b0;
            cw_tick_zero_r <= 1'b0;
            cw_env_max_r   <= 1'b0;
            cw_env_min_r   <= 1'b1;
            cw_step_up_r   <= 1'b0;
            cw_step_down_r <= 1'b0;
            cw_env         <= 8'd0;
            rf_active_pre  <= 1'b0;
            rf_active      <= 1'b0;
        end else begin
            cw_mode_r      <= tx_enable && (tx_mode == 2'd1);
            cw_key_r       <= cw_key;
            cw_idle_r      <= tx_enable && (tx_mode != 2'd1);
            cw_env_max_r   <= (cw_env == 8'hFF);
            cw_env_min_r   <= (cw_env == 8'd0);
            rf_active_pre  <= cw_idle_r || (cw_mode_r && !cw_env_min_r);
            rf_active      <= rf_active_pre;

            cw_step_up_r   <= cw_mode_r && ce_30m && cw_tick_zero_r &&  cw_key_r && !cw_env_max_r;
            cw_step_down_r <= cw_mode_r && ce_30m && cw_tick_zero_r && !cw_key_r && !cw_env_min_r;

            if (!cw_mode_r) begin
                cw_pre         <= 5'd16;
                cw_cnt         <= 5'd17;
                cw_pre_zero_r  <= 1'b0;
                cw_cnt_zero_r  <= 1'b0;
                cw_tick_zero_r <= 1'b0;
                cw_env         <= 8'd0;
            end else begin
                if (ce_30m) begin
                    cw_tick_zero_r <= cw_cnt_zero_r && (cw_pre == 5'd1);
                    if (cw_pre_zero_r) begin
                        cw_pre        <= 5'd16;
                        cw_pre_zero_r <= 1'b0;
                        if (cw_cnt_zero_r) begin
                            cw_cnt        <= 5'd17;
                            cw_cnt_zero_r <= 1'b0;
                        end else begin
                            cw_cnt        <= cw_cnt - 5'd1;
                            cw_cnt_zero_r <= (cw_cnt == 5'd1);
                        end
                    end else begin
                        cw_pre        <= cw_pre - 5'd1;
                        cw_pre_zero_r <= (cw_pre == 5'd1);
                    end
                end

                if (cw_step_up_r)
                    cw_env <= cw_env + 8'd1;
                else if (cw_step_down_r)
                    cw_env <= cw_env - 8'd1;
            end
        end
    end

    function automatic signed [15:0] half_sum16(input signed [15:0] a, input signed [15:0] b);
        reg signed [16:0] s;
        begin
            s = $signed({a[15], a}) + $signed({b[15], b});
            half_sum16 = s[16:1];
        end
    endfunction

    wire signed [15:0] cw_amp   = $signed({1'b0, cw_env, 7'd0});
    wire signed [15:0] tone_amp = 16'sd32000;

    /* Monotonic 2x linear baseband interpolator (30.72 -> 61.44 MSPS) */
    reg signed [15:0] i_prev, q_prev;
    reg signed [15:0] i_bb_61m, q_bb_61m;

    /* Stage 0..8 pipeline registers */
    reg signed [15:0] i_stage, q_stage;
    reg signed [15:0] i_stage_d, q_stage_d;
    reg signed [8:0]  gain_d;
    reg signed [24:0] i_gain_prod, q_gain_prod;
    reg [7:0]         i_gain_lo8, q_gain_lo8;
    reg               i_gain_c, q_gain_c;
    reg signed [8:0]  i_gain_hi9, q_gain_hi9;
    reg signed [15:0] i_g, q_g;
    reg signed [15:0] i_g_d, q_g_d;
    reg signed [7:0]  cos_e_d1, sin_e_d1, cos_o_d1, sin_o_d1;
    reg signed [7:0]  cos_e_d2, sin_e_d2, cos_o_d2, sin_o_d2;
    reg signed [7:0]  cos_e_d3, sin_e_d3, cos_o_d3, sin_o_d3;
    reg signed [7:0]  cos_e_d4, sin_e_d4, cos_o_d4, sin_o_d4;
    reg signed [7:0]  cos_e_d4b, sin_e_d4b, cos_o_d4b, sin_o_d4b;
    reg signed [7:0]  cos_e_d5, sin_e_d5, cos_o_d5, sin_o_d5;
    reg signed [23:0] prod_i_e, prod_q_e, prod_i_o, prod_q_o;
    reg [23:0]        prod_i_e_r, prod_q_e_inv_r, prod_i_o_r, prod_q_o_inv_r;
    reg               rf_e_c0, rf_o_c0;
    reg               rf_e_c1, rf_o_c1;
    reg               rf_e_c2, rf_o_c2;
    reg               rf_e_c3, rf_o_c3;
    reg [4:0]         prod_i_e_mid1_6a, prod_q_e_inv_mid1_6a;
    reg [4:0]         prod_i_o_mid1_6a, prod_q_o_inv_mid1_6a;
    reg [3:0]         prod_i_e_mid2_6a, prod_q_e_inv_mid2_6a;
    reg [3:0]         prod_i_o_mid2_6a, prod_q_o_inv_mid2_6a;
    reg [3:0]         prod_i_e_mid2_6b, prod_q_e_inv_mid2_6b;
    reg [3:0]         prod_i_o_mid2_6b, prod_q_o_inv_mid2_6b;
    reg [10:0]        prod_i_e_hi_6a, prod_q_e_inv_hi_6a;
    reg [10:0]        prod_i_o_hi_6a, prod_q_o_inv_hi_6a;
    reg [10:0]        prod_i_e_hi_6b, prod_q_e_inv_hi_6b;
    reg [10:0]        prod_i_o_hi_6b, prod_q_o_inv_hi_6b;
    reg [10:0]        prod_i_e_hi_6c, prod_q_e_inv_hi_6c;
    reg [10:0]        prod_i_o_hi_6c, prod_q_o_inv_hi_6c;
    reg [5:0]         rf_e_hi_lo6, rf_o_hi_lo6;
    reg [4:0]         prod_i_e_hi_top5, prod_q_e_inv_hi_top5;
    reg [4:0]         prod_i_o_hi_top5, prod_q_o_inv_hi_top5;
    reg signed [10:0] rf_e, rf_o;
    reg               rf_rnd_e_c, rf_rnd_o_c;
    reg [5:0]         rf_rnd_e_lo6, rf_rnd_o_lo6;
    reg [4:0]         rf_e_top5, rf_o_top5;
    reg signed [10:0] rf_rnd_e, rf_rnd_o;
    reg               pos_ovf_e, neg_ovf_e;
    reg               pos_ovf_o, neg_ovf_o;
    reg [7:0]         rf_rnd_e_d, rf_rnd_o_d;
    reg signed [7:0]  dac_even_sat, dac_odd_sat;

    wire [5:0] rf_e_lo5  = {1'b0, prod_i_e_r[4:0]}      + {1'b0, prod_q_e_inv_r[4:0]}      + 6'd1;
    wire [5:0] rf_o_lo5  = {1'b0, prod_i_o_r[4:0]}      + {1'b0, prod_q_o_inv_r[4:0]}      + 6'd1;
    wire [5:0] rf_e_mid1 = {1'b0, prod_i_e_mid1_6a}     + {1'b0, prod_q_e_inv_mid1_6a}     + {5'd0, rf_e_c0};
    wire [5:0] rf_o_mid1 = {1'b0, prod_i_o_mid1_6a}     + {1'b0, prod_q_o_inv_mid1_6a}     + {5'd0, rf_o_c0};
    wire [4:0] rf_e_mid2 = {1'b0, prod_i_e_mid2_6b}     + {1'b0, prod_q_e_inv_mid2_6b}     + {4'd0, rf_e_c1};
    wire [4:0] rf_o_mid2 = {1'b0, prod_i_o_mid2_6b}     + {1'b0, prod_q_o_inv_mid2_6b}     + {4'd0, rf_o_c1};
    wire [4:0] rf_rnd_e_hi5 = rf_e_top5 + {4'd0, rf_rnd_e_c};
    wire [4:0] rf_rnd_o_hi5 = rf_o_top5 + {4'd0, rf_rnd_o_c};

    wire signed [8:0]  i_gain_hi_sum = i_gain_hi9 + $signed({8'd0, i_gain_c});
    wire signed [8:0]  q_gain_hi_sum = q_gain_hi9 + $signed({8'd0, q_gain_c});
    wire signed [15:0] i_gain_s16 = (!i_gain_hi_sum[8] && i_gain_hi_sum[7]) ? 16'sd32767 :
                                    ( i_gain_hi_sum[8] && !i_gain_hi_sum[7]) ? -16'sd32768 :
                                    $signed({i_gain_hi_sum[7:0], i_gain_lo8});
    wire signed [15:0] q_gain_s16 = (!q_gain_hi_sum[8] && q_gain_hi_sum[7]) ? 16'sd32767 :
                                    ( q_gain_hi_sum[8] && !q_gain_hi_sum[7]) ? -16'sd32768 :
                                    $signed({q_gain_hi_sum[7:0], q_gain_lo8});

    /* Reset-free DSP input/output pipeline ONLY (allows clean SB_MAC16 packing
       without swallowing downstream fabric buffers) */
    always @(posedge clk_61m) begin
        i_stage_d   <= i_stage;
        q_stage_d   <= q_stage;
        gain_d      <= $signed({1'b0, tx_gain});
        i_gain_prod <= i_stage_d * gain_d;
        q_gain_prod <= q_stage_d * gain_d;

        i_g_d       <= i_g;
        q_g_d       <= q_g;
        cos_e_d5    <= cos_e_d4b;
        sin_e_d5    <= sin_e_d4b;
        cos_o_d5    <= cos_o_d4b;
        sin_o_d5    <= sin_o_d4b;
        prod_i_e    <= i_g_d * cos_e_d5;
        prod_q_e    <= q_g_d * sin_e_d5;
        prod_i_o    <= i_g_d * cos_o_d5;
        prod_q_o    <= q_g_d * sin_o_d5;
    end

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            i_prev       <= 16'sd0;
            q_prev       <= 16'sd0;
            i_bb_61m     <= 16'sd0;
            q_bb_61m     <= 16'sd0;
            i_stage      <= 16'sd0;
            q_stage      <= 16'sd0;
            i_gain_lo8   <= 8'd0;
            q_gain_lo8   <= 8'd0;
            i_gain_c     <= 1'b0;
            q_gain_c     <= 1'b0;
            i_gain_hi9   <= 9'sd0;
            q_gain_hi9   <= 9'sd0;
            i_g          <= 16'sd0;
            q_g          <= 16'sd0;
            cos_e_d1     <= 8'sd0;
            sin_e_d1     <= 8'sd0;
            cos_o_d1     <= 8'sd0;
            sin_o_d1     <= 8'sd0;
            cos_e_d2     <= 8'sd0;
            sin_e_d2     <= 8'sd0;
            cos_o_d2     <= 8'sd0;
            sin_o_d2     <= 8'sd0;
            cos_e_d3     <= 8'sd0;
            sin_e_d3     <= 8'sd0;
            cos_o_d3     <= 8'sd0;
            sin_o_d3     <= 8'sd0;
            cos_e_d4     <= 8'sd0;
            sin_e_d4     <= 8'sd0;
            cos_o_d4     <= 8'sd0;
            sin_o_d4     <= 8'sd0;
            cos_e_d4b    <= 8'sd0;
            sin_e_d4b    <= 8'sd0;
            cos_o_d4b    <= 8'sd0;
            sin_o_d4b    <= 8'sd0;
            prod_i_e_r     <= 24'd0;
            prod_q_e_inv_r <= 24'hFFFFFF;
            prod_i_o_r     <= 24'd0;
            prod_q_o_inv_r <= 24'hFFFFFF;
            rf_e_c0        <= 1'b0;
            rf_o_c0        <= 1'b0;
            rf_e_c1        <= 1'b0;
            rf_o_c1        <= 1'b0;
            rf_e_c2        <= 1'b0;
            rf_o_c2        <= 1'b0;
            rf_e_c3        <= 1'b0;
            rf_o_c3        <= 1'b0;
            prod_i_e_mid1_6a     <= 5'd0;
            prod_q_e_inv_mid1_6a <= 5'd0;
            prod_i_o_mid1_6a     <= 5'd0;
            prod_q_o_inv_mid1_6a <= 5'd0;
            prod_i_e_mid2_6a     <= 4'd0;
            prod_q_e_inv_mid2_6a <= 4'd0;
            prod_i_o_mid2_6a     <= 4'd0;
            prod_q_o_inv_mid2_6a <= 4'd0;
            prod_i_e_mid2_6b     <= 4'd0;
            prod_q_e_inv_mid2_6b <= 4'd0;
            prod_i_o_mid2_6b     <= 4'd0;
            prod_q_o_inv_mid2_6b <= 4'd0;
            prod_i_e_hi_6a       <= 11'd0;
            prod_q_e_inv_hi_6a   <= 11'd0;
            prod_i_o_hi_6a       <= 11'd0;
            prod_q_o_inv_hi_6a   <= 11'd0;
            prod_i_e_hi_6b       <= 11'd0;
            prod_q_e_inv_hi_6b   <= 11'd0;
            prod_i_o_hi_6b       <= 11'd0;
            prod_q_o_inv_hi_6b   <= 11'd0;
            prod_i_e_hi_6c       <= 11'd0;
            prod_q_e_inv_hi_6c   <= 11'd0;
            prod_i_o_hi_6c       <= 11'd0;
            prod_q_o_inv_hi_6c   <= 11'd0;
            rf_e_hi_lo6          <= 6'd0;
            rf_o_hi_lo6          <= 6'd0;
            prod_i_e_hi_top5     <= 5'd0;
            prod_q_e_inv_hi_top5 <= 5'd0;
            prod_i_o_hi_top5     <= 5'd0;
            prod_q_o_inv_hi_top5 <= 5'd0;
            rf_e         <= 11'sd0;
            rf_o         <= 11'sd0;
            rf_rnd_e_c   <= 1'b0;
            rf_rnd_o_c   <= 1'b0;
            rf_rnd_e_lo6 <= 6'd0;
            rf_rnd_o_lo6 <= 6'd0;
            rf_e_top5    <= 5'd0;
            rf_o_top5    <= 5'd0;
            rf_rnd_e     <= 11'sd0;
            rf_rnd_o     <= 11'sd0;
            pos_ovf_e    <= 1'b0;
            neg_ovf_e    <= 1'b0;
            pos_ovf_o    <= 1'b0;
            neg_ovf_o    <= 1'b0;
            rf_rnd_e_d   <= 8'd0;
            rf_rnd_o_d   <= 8'd0;
            dac_even_sat <= 8'sd0;
            dac_odd_sat  <= 8'sd0;
            dac_even_out <= 8'h80;
            dac_odd_out  <= 8'h80;
        end else begin
            /* Monotonic 30.72 -> 61.44 MSPS linear baseband interpolation */
            if (ce_30m) begin
                i_prev   <= i_baseband;
                q_prev   <= q_baseband;
                i_bb_61m <= i_baseband;
                q_bb_61m <= q_baseband;
            end else begin
                i_bb_61m <= half_sum16(i_prev, i_baseband);
                q_bb_61m <= half_sum16(q_prev, q_baseband);
            end

            /* Stage 0: Mode mux */
            case (tx_mode)
                2'd1: begin
                    i_stage <= cw_amp;
                    q_stage <= 16'sd0;
                end
                2'd2: begin
                    i_stage <= tone_amp;
                    q_stage <= 16'sd0;
                end
                default: begin
                    i_stage <= i_bb_61m;
                    q_stage <= q_bb_61m;
                end
            endcase
            cos_e_d1 <= cos_even;
            sin_e_d1 <= sin_even;
            cos_o_d1 <= cos_odd;
            sin_o_d1 <= sin_odd;

            /* Delay NCO phase through TX_GAIN DSP + 2-stage rounding (d2=stage_d, d3=prod, d4=rnd_lo, d4b=i_g) */
            cos_e_d2 <= cos_e_d1;
            sin_e_d2 <= sin_e_d1;
            cos_o_d2 <= cos_o_d1;
            sin_o_d2 <= sin_o_d1;

            cos_e_d3 <= cos_e_d2;
            sin_e_d3 <= sin_e_d2;
            cos_o_d3 <= cos_o_d2;
            sin_o_d3 <= sin_o_d2;

            /* Stage 3a: Low 8-bit TX_GAIN rounding + register top 9 bits */
            {i_gain_c, i_gain_lo8} <= {1'b0, i_gain_prod[15:8]} + {8'd0, i_gain_prod[7]};
            {q_gain_c, q_gain_lo8} <= {1'b0, q_gain_prod[15:8]} + {8'd0, q_gain_prod[7]};
            i_gain_hi9             <= $signed(i_gain_prod[24:16]);
            q_gain_hi9             <= $signed(q_gain_prod[24:16]);
            cos_e_d4               <= cos_e_d3;
            sin_e_d4               <= sin_e_d3;
            cos_o_d4               <= cos_o_d3;
            sin_o_d4               <= sin_o_d3;

            /* Stage 3b: High 9-bit rounding add + saturation to 16-bit scaled I/Q */
            i_g       <= i_gain_s16;
            q_g       <= q_gain_s16;
            cos_e_d4b <= cos_e_d4;
            sin_e_d4b <= sin_e_d4;
            cos_o_d4b <= cos_o_d4;
            sin_o_d4b <= sin_o_d4;

            /* Stage 5b: Fabric buffer decoupling cross-chip SB_MAC16 outputs */
            prod_i_e_r     <= prod_i_e;
            prod_q_e_inv_r <= ~prod_q_e;
            prod_i_o_r     <= prod_i_o;
            prod_q_o_inv_r <= ~prod_q_o;

            /* Stage 6a: Low 5-bit borrow/carry + forward upper bits */
            rf_e_c0              <= rf_e_lo5[5];
            prod_i_e_mid1_6a     <= prod_i_e_r[9:5];
            prod_q_e_inv_mid1_6a <= prod_q_e_inv_r[9:5];
            prod_i_e_mid2_6a     <= prod_i_e_r[13:10];
            prod_q_e_inv_mid2_6a <= prod_q_e_inv_r[13:10];
            prod_i_e_hi_6a       <= {prod_i_e_r[23], prod_i_e_r[23:14]};
            prod_q_e_inv_hi_6a   <= {prod_q_e_inv_r[23], prod_q_e_inv_r[23:14]};

            rf_o_c0              <= rf_o_lo5[5];
            prod_i_o_mid1_6a     <= prod_i_o_r[9:5];
            prod_q_o_inv_mid1_6a <= prod_q_o_inv_r[9:5];
            prod_i_o_mid2_6a     <= prod_i_o_r[13:10];
            prod_q_o_inv_mid2_6a <= prod_q_o_inv_r[13:10];
            prod_i_o_hi_6a       <= {prod_i_o_r[23], prod_i_o_r[23:14]};
            prod_q_o_inv_hi_6a   <= {prod_q_o_inv_r[23], prod_q_o_inv_r[23:14]};

            /* Stage 6b: Mid1 5-bit carry */
            rf_e_c1              <= rf_e_mid1[5];
            prod_i_e_mid2_6b     <= prod_i_e_mid2_6a;
            prod_q_e_inv_mid2_6b <= prod_q_e_inv_mid2_6a;
            prod_i_e_hi_6b       <= prod_i_e_hi_6a;
            prod_q_e_inv_hi_6b   <= prod_q_e_inv_hi_6a;

            rf_o_c1              <= rf_o_mid1[5];
            prod_i_o_mid2_6b     <= prod_i_o_mid2_6a;
            prod_q_o_inv_mid2_6b <= prod_q_o_inv_mid2_6a;
            prod_i_o_hi_6b       <= prod_i_o_hi_6a;
            prod_q_o_inv_hi_6b   <= prod_q_o_inv_hi_6a;

            /* Stage 6c: Mid2 4-bit carry */
            rf_e_c2            <= rf_e_mid2[4];
            prod_i_e_hi_6c     <= prod_i_e_hi_6b;
            prod_q_e_inv_hi_6c <= prod_q_e_inv_hi_6b;

            rf_o_c2            <= rf_o_mid2[4];
            prod_i_o_hi_6c     <= prod_i_o_hi_6b;
            prod_q_o_inv_hi_6c <= prod_q_o_inv_hi_6b;

            /* Stage 6d: Top 6-bit add + forward top 5 bits */
            {rf_e_c3, rf_e_hi_lo6} <= {1'b0, prod_i_e_hi_6c[5:0]} + {1'b0, prod_q_e_inv_hi_6c[5:0]} + {6'd0, rf_e_c2};
            prod_i_e_hi_top5       <= prod_i_e_hi_6c[10:6];
            prod_q_e_inv_hi_top5   <= prod_q_e_inv_hi_6c[10:6];

            {rf_o_c3, rf_o_hi_lo6} <= {1'b0, prod_i_o_hi_6c[5:0]} + {1'b0, prod_q_o_inv_hi_6c[5:0]} + {6'd0, rf_o_c2};
            prod_i_o_hi_top5       <= prod_i_o_hi_6c[10:6];
            prod_q_o_inv_hi_top5   <= prod_q_o_inv_hi_6c[10:6];

            /* Stage 6e: Top 5-bit Re[(I + jQ) e^(j w t)] = I*cos - Q*sin */
            rf_e <= $signed({prod_i_e_hi_top5 + prod_q_e_inv_hi_top5 + {4'd0, rf_e_c3}, rf_e_hi_lo6});
            rf_o <= $signed({prod_i_o_hi_top5 + prod_q_o_inv_hi_top5 + {4'd0, rf_o_c3}, rf_o_hi_lo6});

            /* Stage 7a: Low 6-bit half-LSB rounding register */
            {rf_rnd_e_c, rf_rnd_e_lo6} <= {1'b0, rf_e[5:0]} + 7'd1;
            rf_e_top5                  <= rf_e[10:6];
            {rf_rnd_o_c, rf_rnd_o_lo6} <= {1'b0, rf_o[5:0]} + 7'd1;
            rf_o_top5                  <= rf_o[10:6];

            /* Stage 7b: Top 5-bit half-LSB rounding register */
            rf_rnd_e <= $signed({rf_rnd_e_hi5, rf_rnd_e_lo6});
            rf_rnd_o <= $signed({rf_rnd_o_hi5, rf_rnd_o_lo6});

            /* Stage 8a_pre: Register saturation flags separately from mux */
            pos_ovf_e  <= !rf_rnd_e[10] && (|rf_rnd_e[9:8]);
            neg_ovf_e  <=  rf_rnd_e[10] && (!(&rf_rnd_e[9:8]) || (rf_rnd_e[7:1] == 7'd0));
            rf_rnd_e_d <= rf_rnd_e[8:1];

            pos_ovf_o  <= !rf_rnd_o[10] && (|rf_rnd_o[9:8]);
            neg_ovf_o  <=  rf_rnd_o[10] && (!(&rf_rnd_o[9:8]) || (rf_rnd_o[7:1] == 7'd0));
            rf_rnd_o_d <= rf_rnd_o[8:1];

            /* Stage 8a: 1-LUT saturation mux to signed 8-bit */
            dac_even_sat <= pos_ovf_e ? 8'sd127 : (neg_ovf_e ? -8'sd127 : $signed(rf_rnd_e_d));
            dac_odd_sat  <= pos_ovf_o ? 8'sd127 : (neg_ovf_o ? -8'sd127 : $signed(rf_rnd_o_d));

            /* Stage 8b: 1-LUT rf_active gating + offset binary DAC encoding */
            dac_even_out <= rf_active_pre ? {~dac_even_sat[7], dac_even_sat[6:0]} : 8'h80;
            dac_odd_out  <= rf_active_pre ? {~dac_odd_sat[7],  dac_odd_sat[6:0]}  : 8'h80;
        end
    end
endmodule
