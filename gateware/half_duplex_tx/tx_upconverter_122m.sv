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
    /* ~2.54 ms CW ramp ticked at 30.72 MHz rate (255 * 306 cycles = 17 * 18).
       Free-running one-hot shift rings eliminate 5-bit carry chains & mux loops. */
    reg        cw_mode_r;
    reg        cw_key_r;
    reg        cw_idle_r;
    reg [16:0] cw_pre_ring;
    reg [17:0] cw_cnt_ring;
    reg        cw_tick_zero_r;
    reg        cw_env_max_r;
    reg        cw_env_min_r;
    reg        cw_step_up_r;
    reg        cw_step_down_r;
    reg        cw_lo4_up_c_r;
    reg        cw_lo4_dn_c_r;
    reg [7:0]  cw_env;

    reg        rf_active_pre;

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            cw_mode_r      <= 1'b0;
            cw_key_r       <= 1'b0;
            cw_idle_r      <= 1'b0;
            cw_pre_ring    <= 17'd1;
            cw_cnt_ring    <= 18'd1;
            cw_tick_zero_r <= 1'b0;
            cw_env_max_r   <= 1'b0;
            cw_env_min_r   <= 1'b1;
            cw_step_up_r   <= 1'b0;
            cw_step_down_r <= 1'b0;
            cw_lo4_up_c_r  <= 1'b0;
            cw_lo4_dn_c_r  <= 1'b1;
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

            if (ce_30m) begin
                cw_pre_ring    <= {cw_pre_ring[15:0], cw_pre_ring[16]};
                cw_tick_zero_r <= cw_cnt_ring[17] && cw_pre_ring[15];
                if (cw_pre_ring[16])
                    cw_cnt_ring <= {cw_cnt_ring[16:0], cw_cnt_ring[17]};
            end

            cw_step_up_r   <= cw_mode_r && ce_30m && cw_tick_zero_r &&  cw_key_r && !cw_env_max_r;
            cw_step_down_r <= cw_mode_r && ce_30m && cw_tick_zero_r && !cw_key_r && !cw_env_min_r;
            cw_lo4_up_c_r  <= (cw_env[3:0] == 4'hF);
            cw_lo4_dn_c_r  <= (cw_env[3:0] == 4'h0);

            if (!cw_mode_r) begin
                cw_env <= 8'd0;
            end else if (cw_step_up_r) begin
                cw_env[3:0] <= cw_env[3:0] + 4'd1;
                if (cw_lo4_up_c_r)
                    cw_env[7:4] <= cw_env[7:4] + 4'd1;
            end else if (cw_step_down_r) begin
                cw_env[3:0] <= cw_env[3:0] - 4'd1;
                if (cw_lo4_dn_c_r)
                    cw_env[7:4] <= cw_env[7:4] - 4'd1;
            end
        end
    end

    wire signed [15:0] cw_amp   = $signed({1'b0, cw_env, cw_env[7:1]});
    wire signed [15:0] tone_amp = 16'sd32767;

    /* Two-stage 8+9-bit pipelined 2x linear baseband interpolator (30.72 -> 61.44 MSPS) */
    reg signed [15:0] i_prev = 16'sd0, q_prev = 16'sd0;
    reg signed [15:0] i_prev_d = 16'sd0, q_prev_d = 16'sd0;
    reg [7:0]         i_sum_lo8 = 8'd0, q_sum_lo8 = 8'd0;
    reg               i_sum_c = 1'b0, q_sum_c = 1'b0;
    reg signed [8:0]  i_sum_hi9 = 9'sd0, q_sum_hi9 = 9'sd0;
    reg [6:0]         i_sum_lo7 = 7'd0, q_sum_lo7 = 7'd0;
    reg signed [15:0] i_bb_61m = 16'sd0, q_bb_61m = 16'sd0;

    /* Stage 0..8 pipeline registers */
    reg signed [15:0] i_stage, q_stage;
    reg signed [15:0] i_stage_d, q_stage_d;
    reg               gain_max_r;
    reg               tx_mode_iq_r;
    reg [7:0]         tx_gain_d1;
    reg [8:0]         gain_base_r;
    reg [2:0]         iq_corr_r;
    reg signed [9:0]  gain_d;
    reg signed [25:0] i_gain_prod, q_gain_prod;
    reg [7:0]         i_gain_lo8, q_gain_lo8;
    reg               i_gain_c, q_gain_c;
    reg [7:0]         i_gain_hi8, q_gain_hi8;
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
    reg [7:0]         prod_i_e_mid8_6a, prod_q_e_inv_mid8_6a;
    reg [7:0]         prod_i_o_mid8_6a, prod_q_o_inv_mid8_6a;
    reg [7:0]         prod_i_e_hi8_6a, prod_q_e_inv_hi8_6a;
    reg [7:0]         prod_i_o_hi8_6a, prod_q_o_inv_hi8_6a;
    reg [7:0]         prod_i_e_hi8_6b, prod_q_e_inv_hi8_6b;
    reg [7:0]         prod_i_o_hi8_6b, prod_q_o_inv_hi8_6b;
    reg [7:0]         rf_e_mid8_6b, rf_o_mid8_6b;
    reg signed [10:0] rf_e, rf_o;
    reg               rf_rnd_e_c, rf_rnd_o_c;
    reg [5:0]         rf_rnd_e_lo6, rf_rnd_o_lo6;
    reg [4:0]         rf_e_top5, rf_o_top5;
    reg signed [10:0] rf_rnd_e, rf_rnd_o;
    reg               pos_ovf_e, neg_ovf_e;
    reg               pos_ovf_o, neg_ovf_o;
    reg [7:0]         rf_rnd_e_d, rf_rnd_o_d;
    reg signed [7:0]  dac_even_sat, dac_odd_sat;

    wire [8:0] rf_e_lo8  = {1'b0, prod_i_e_r[7:0]}      + {1'b0, prod_q_e_inv_r[7:0]}      + 9'd1;
    wire [8:0] rf_o_lo8  = {1'b0, prod_i_o_r[7:0]}      + {1'b0, prod_q_o_inv_r[7:0]}      + 9'd1;
    wire signed [8:0] rf_e_top9 = $signed({prod_i_e_hi8_6b[7], prod_i_e_hi8_6b}) +
                                  $signed({prod_q_e_inv_hi8_6b[7], prod_q_e_inv_hi8_6b}) +
                                  $signed({8'd0, rf_e_c1});
    wire signed [8:0] rf_o_top9 = $signed({prod_i_o_hi8_6b[7], prod_i_o_hi8_6b}) +
                                  $signed({prod_q_o_inv_hi8_6b[7], prod_q_o_inv_hi8_6b}) +
                                  $signed({8'd0, rf_o_c1});
    wire [4:0] rf_rnd_e_hi5 = rf_e_top5 + {4'd0, rf_rnd_e_c};
    wire [4:0] rf_rnd_o_hi5 = rf_o_top5 + {4'd0, rf_rnd_o_c};

    /* Reset-free DSP + pure feedforward pipeline registers (saves ~650 async-reset DFFs
       so nextpnr packs PLBs tighter; control/outputs & DSP decouplers stay async-reset). */
    always @(posedge clk_61m) begin
        /* Two-stage 8+9-bit 30.72 -> 61.44 MSPS linear baseband interpolation */
        if (ce_30m) begin
            i_prev    <= i_baseband;
            q_prev    <= q_baseband;
            i_sum_hi9 <= $signed({i_prev_d[15], i_prev_d[15:8]}) + $signed({i_baseband[15], i_baseband[15:8]}) + $signed({8'd0, i_sum_c});
            q_sum_hi9 <= $signed({q_prev_d[15], q_prev_d[15:8]}) + $signed({q_baseband[15], q_baseband[15:8]}) + $signed({8'd0, q_sum_c});
            i_sum_lo7 <= i_sum_lo8[7:1];
            q_sum_lo7 <= q_sum_lo8[7:1];
            i_bb_61m  <= i_prev_d;
            q_bb_61m  <= q_prev_d;
        end else begin
            i_prev_d               <= i_prev;
            q_prev_d               <= q_prev;
            {i_sum_c, i_sum_lo8}   <= {1'b0, i_prev[7:0]} + {1'b0, i_baseband[7:0]};
            {q_sum_c, q_sum_lo8}   <= {1'b0, q_prev[7:0]} + {1'b0, q_baseband[7:0]};
            i_bb_61m               <= $signed({i_sum_hi9, i_sum_lo7});
            q_bb_61m               <= $signed({q_sum_hi9, q_sum_lo7});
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

        /* Stage 1-2: Pre-gain DSP (tx_gain=255 -> 256/256 unity; IQ mode adds 3/128 to cancel 125/128 CIC loss -> 262*125/128 = 0.9995) */
        i_stage_d    <= i_stage;
        q_stage_d    <= q_stage;
        gain_max_r   <= (tx_gain == 8'hFF);
        tx_mode_iq_r <= (tx_mode == 2'd0);
        tx_gain_d1   <= tx_gain;
        gain_base_r  <= {gain_max_r, (gain_max_r ? 8'd0 : tx_gain_d1)};
        iq_corr_r    <= tx_mode_iq_r ? (gain_max_r ? 3'd6 : ({1'b0, tx_gain_d1[7:6]} + {2'b0, tx_gain_d1[7]})) : 3'd0;
        gain_d       <= $signed({1'b0, gain_base_r}) + $signed({7'd0, iq_corr_r});
        i_gain_prod  <= i_stage_d * gain_d;
        q_gain_prod  <= q_stage_d * gain_d;

        /* Delay NCO phase through TX_GAIN DSP + 2-stage rounding */
        cos_e_d2 <= cos_e_d1;
        sin_e_d2 <= sin_e_d1;
        cos_o_d2 <= cos_o_d1;
        sin_o_d2 <= sin_o_d1;

        cos_e_d3 <= cos_e_d2;
        sin_e_d3 <= sin_e_d2;
        cos_o_d3 <= cos_o_d2;
        sin_o_d3 <= sin_o_d2;

        /* Stage 3a: Low 8-bit TX_GAIN rounding + register bits [23:16] */
        {i_gain_c, i_gain_lo8} <= {1'b0, i_gain_prod[15:8]} + {8'd0, i_gain_prod[7]};
        {q_gain_c, q_gain_lo8} <= {1'b0, q_gain_prod[15:8]} + {8'd0, q_gain_prod[7]};
        i_gain_hi8             <= i_gain_prod[23:16];
        q_gain_hi8             <= q_gain_prod[23:16];
        cos_e_d4               <= cos_e_d3;
        sin_e_d4               <= sin_e_d3;
        cos_o_d4               <= cos_o_d3;
        sin_o_d4               <= sin_o_d3;

        /* Stage 3b: High 8-bit rounding add (gain<=256 -> carry=0 when gain=256, zero 16-bit overflow) */
        i_g       <= $signed({i_gain_hi8 + {7'd0, i_gain_c}, i_gain_lo8});
        q_g       <= $signed({q_gain_hi8 + {7'd0, q_gain_c}, q_gain_lo8});
        cos_e_d4b <= cos_e_d4;
        sin_e_d4b <= sin_e_d4;
        cos_o_d4b <= cos_o_d4;
        sin_o_d4b <= sin_o_d4;

        /* Stage 4-5a: Quadrature mixer DSPs */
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

        /* Stage 6a: Low 8-bit carry + forward upper bits (max 9-bit carry) */
        rf_e_c0              <= rf_e_lo8[8];
        prod_i_e_mid8_6a     <= prod_i_e_r[15:8];
        prod_q_e_inv_mid8_6a <= prod_q_e_inv_r[15:8];
        prod_i_e_hi8_6a      <= prod_i_e_r[23:16];
        prod_q_e_inv_hi8_6a  <= prod_q_e_inv_r[23:16];

        rf_o_c0              <= rf_o_lo8[8];
        prod_i_o_mid8_6a     <= prod_i_o_r[15:8];
        prod_q_o_inv_mid8_6a <= prod_q_o_inv_r[15:8];
        prod_i_o_hi8_6a      <= prod_i_o_r[23:16];
        prod_q_o_inv_hi8_6a  <= prod_q_o_inv_r[23:16];

        /* Stage 6b: Mid 8-bit add + forward top 8 bits */
        {rf_e_c1, rf_e_mid8_6b} <= {1'b0, prod_i_e_mid8_6a} + {1'b0, prod_q_e_inv_mid8_6a} + {8'd0, rf_e_c0};
        prod_i_e_hi8_6b         <= prod_i_e_hi8_6a;
        prod_q_e_inv_hi8_6b     <= prod_q_e_inv_hi8_6a;

        {rf_o_c1, rf_o_mid8_6b} <= {1'b0, prod_i_o_mid8_6a} + {1'b0, prod_q_o_inv_mid8_6a} + {8'd0, rf_o_c0};
        prod_i_o_hi8_6b         <= prod_i_o_hi8_6a;
        prod_q_o_inv_hi8_6b     <= prod_q_o_inv_hi8_6a;

        /* Stage 6c: Top 9-bit Re[(I + jQ) e^(j w t)] = I*cos - Q*sin */
        rf_e <= $signed({rf_e_top9, rf_e_mid8_6b[7:6]});
        rf_o <= $signed({rf_o_top9, rf_o_mid8_6b[7:6]});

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
    end

    /* Keep async reset on DSP output decouplers (prevents Yosys ice40_dsp O_REG
       driver conflicts) and DAC output clamp (guaranteed 0x80 until POR finishes). */
    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            prod_i_e_r     <= 24'd0;
            prod_q_e_inv_r <= 24'hFFFFFF;
            prod_i_o_r     <= 24'd0;
            prod_q_o_inv_r <= 24'hFFFFFF;
            dac_even_out   <= 8'h80;
            dac_odd_out    <= 8'h80;
        end else begin
            /* Stage 5b: Fabric buffer decoupling cross-chip SB_MAC16 outputs */
            prod_i_e_r     <= prod_i_e;
            prod_q_e_inv_r <= ~prod_q_e;
            prod_i_o_r     <= prod_i_o;
            prod_q_o_inv_r <= ~prod_q_o;

            /* Stage 8b: 1-LUT rf_active gating + offset binary DAC encoding */
            dac_even_out <= rf_active_pre ? {~dac_even_sat[7], dac_even_sat[6:0]} : 8'h80;
            dac_odd_out  <= rf_active_pre ? {~dac_odd_sat[7],  dac_odd_sat[6:0]}  : 8'h80;
        end
    end
endmodule
