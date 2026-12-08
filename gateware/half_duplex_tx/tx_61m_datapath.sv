`timescale 1ns/1ps

//=============================================================================
// File: tx_61m_datapath.sv
// Description: Synchronous 61.44 MHz (with 30.72 MHz ce_30m tick) copies of the
//              verified Dev-iCE I2S master, I2S slave RX, 2x FIR interpolator,
//              and 3-stage CIC interpolator.
//              Keeping these on the single clk_61m global clock tree removes
//              all CDC between I2S/FIR/CIC and the 61.44 MHz dual-phase DUC.
//=============================================================================

module i2s_clock_master_61m (
    input  wire clk_61m,
    input  wire ce_30m,
    input  wire reset_n,
    input  wire rate_96,
    output reg  i2s_bck,
    output reg  i2s_ws
);
    reg       rate_96_r;
    reg [3:0] bck_div;
    reg       bck_pre_tick;
    reg       bck_tick;
    reg       ws_set_r;
    reg       ws_clr_r;
    reg       bit_inc_r;
    reg [5:0] bit_cnt;
    reg       bit_is_31;
    reg       bit_is_63;

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            rate_96_r    <= 1'b0;
            bck_div      <= 4'd9;
            bck_pre_tick <= 1'b0;
            bck_tick     <= 1'b0;
            ws_set_r     <= 1'b0;
            ws_clr_r     <= 1'b0;
            bit_inc_r    <= 1'b0;
            bit_cnt      <= 6'd63;
            bit_is_31    <= 1'b0;
            bit_is_63    <= 1'b1;
            i2s_bck      <= 1'b0;
            i2s_ws       <= 1'b1;
        end else begin
            rate_96_r    <= rate_96;
            bck_pre_tick <= (bck_div == 4'd2);
            bck_tick     <= bck_pre_tick;
            ws_set_r     <= bck_pre_tick && !i2s_bck && bit_is_31;
            ws_clr_r     <= bck_pre_tick && !i2s_bck && bit_is_63;
            bit_inc_r    <= bck_pre_tick && !i2s_bck && !bit_is_31 && !bit_is_63;

            if (bck_tick) begin
                bck_div <= rate_96_r ? 4'd4 : 4'd9;
                i2s_bck <= ~i2s_bck;
            end else begin
                bck_div <= bck_div - 4'd1;
            end

            if (ws_set_r) begin
                i2s_ws    <= 1'b1;
                bit_cnt   <= 6'd32;
                bit_is_31 <= 1'b0;
                bit_is_63 <= 1'b0;
            end else if (ws_clr_r) begin
                i2s_ws    <= 1'b0;
                bit_cnt   <= 6'd0;
                bit_is_31 <= 1'b0;
                bit_is_63 <= 1'b0;
            end else if (bit_inc_r) begin
                bit_cnt   <= bit_cnt + 6'd1;
                bit_is_31 <= (bit_cnt == 6'd30);
                bit_is_63 <= (bit_cnt == 6'd62);
            end
        end
    end
endmodule

module i2s_slave_rx_61m (
    input  wire               clk_61m,
    input  wire               ce_30m,
    input  wire               reset_n,
    input  wire               i2s_bck,
    input  wire               i2s_ws,
    input  wire               i2s_tx_data,
    output reg  signed [23:0] sample_i,
    output reg  signed [23:0] sample_q,
    output reg                sample_valid
);
    reg data_s1, data_s2;
    reg bck_d1, bck_d2, bck_d3;
    reg ws_d1, ws_d2;

    reg        prev_ws;
    reg        synced;
    reg [4:0]  bit_cnt;
    reg [31:0] shift_reg;
    reg signed [23:0] left_latch;

    reg        bck_rising_r;
    reg        bit_is_31_r;
    reg        do_ws_edge_r;
    reg        do_shift_r;
    reg        do_cnt_inc_r;
    reg        do_latch_l_r;
    reg        do_latch_iq_r;

    wire [31:0] next_word = {shift_reg[30:0], data_s2};

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            data_s1       <= 1'b0;
            data_s2       <= 1'b0;
            bck_d1        <= 1'b0;
            bck_d2        <= 1'b0;
            bck_d3        <= 1'b0;
            ws_d1         <= 1'b0;
            ws_d2         <= 1'b0;
            prev_ws       <= 1'b0;
            synced        <= 1'b0;
            bit_cnt       <= 5'd0;
            bck_rising_r  <= 1'b0;
            bit_is_31_r   <= 1'b0;
            shift_reg     <= 32'd0;
            left_latch    <= 24'sd0;
            sample_i      <= 24'sd0;
            sample_q      <= 24'sd0;
            sample_valid  <= 1'b0;
            do_ws_edge_r  <= 1'b0;
            do_shift_r    <= 1'b0;
            do_cnt_inc_r  <= 1'b0;
            do_latch_l_r  <= 1'b0;
            do_latch_iq_r <= 1'b0;
        end else begin
            /* Pre-decode on !ce_30m using pre-registered bck_rising_r and bit_is_31_r (<=2 LUT4s) */
            do_ws_edge_r  <= !ce_30m && bck_rising_r && (ws_d2 != prev_ws);
            do_shift_r    <= !ce_30m && bck_rising_r && (ws_d2 == prev_ws);
            do_cnt_inc_r  <= !ce_30m && bck_rising_r && (ws_d2 == prev_ws) && !bit_is_31_r;
            do_latch_l_r  <= !ce_30m && bck_rising_r &&  ws_d2 && !prev_ws && synced && bit_is_31_r;
            do_latch_iq_r <= !ce_30m && bck_rising_r && !ws_d2 &&  prev_ws && synced && bit_is_31_r;

            if (ce_30m) begin
                data_s1      <= i2s_tx_data;
                data_s2      <= data_s1;
                bck_d1       <= i2s_bck;
                bck_d2       <= bck_d1;
                bck_d3       <= bck_d2;
                bck_rising_r <= bck_d1 && !bck_d2;
                ws_d1        <= i2s_ws;
                ws_d2        <= ws_d1;
                sample_valid <= 1'b0;

                if (do_latch_l_r)
                    left_latch <= $signed(next_word[31:8]);
                if (do_latch_iq_r) begin
                    sample_i     <= left_latch;
                    sample_q     <= $signed(next_word[31:8]);
                    sample_valid <= 1'b1;
                end

                if (do_ws_edge_r) begin
                    prev_ws     <= ws_d2;
                    synced      <= 1'b1;
                    bit_cnt     <= 5'd0;
                    bit_is_31_r <= 1'b0;
                    shift_reg   <= 32'd0;
                end else begin
                    if (do_shift_r)
                        shift_reg <= next_word;
                    if (do_cnt_inc_r) begin
                        bit_cnt     <= bit_cnt + 5'd1;
                        bit_is_31_r <= (bit_cnt == 5'd30);
                    end
                end
            end
        end
    end
endmodule

module tx_fir_interp_61m (
    input  wire               clk_61m,
    input  wire               ce_30m,
    input  wire               reset_n,
    input  wire               rate_select,
    input  wire signed [23:0] i_in,
    input  wire signed [23:0] q_in,
    input  wire               valid_in,
    output reg  signed [15:0] i_out,
    output reg  signed [15:0] q_out,
    output reg                valid_out
);
    localparam signed [15:0] H0 =  16'sd18070;
    localparam signed [15:0] H1 =  16'sd10770;
    localparam signed [15:0] H2 = -16'sd987;
    localparam signed [15:0] H3 = -16'sd3714;
    localparam signed [15:0] H4 =  16'sd176;
    localparam signed [15:0] H5 =  16'sd1582;
    localparam signed [15:0] H6 = -16'sd29;
    localparam signed [15:0] H7 = -16'sd613;
    localparam signed [15:0] H8 = -16'sd3;
    localparam signed [15:0] H9 =  16'sd167;

    reg [7:0]         i_rnd_lo8 = 8'd0, q_rnd_lo8 = 8'd0;
    reg [7:0]         i_rnd_lo8_d = 8'd0, q_rnd_lo8_d = 8'd0;
    reg               i_rnd_c = 1'b0, q_rnd_c = 1'b0;
    reg signed [8:0]  i_in_hi9 = 9'sd0, q_in_hi9 = 9'sd0;
    reg signed [8:0]  i_rnd_hi9_r = 9'sd0, q_rnd_hi9_r = 9'sd0;

    reg signed [15:0] i_q16_r = 16'sd0, q_q16_r = 16'sd0;
    reg               valid_in_d1, valid_in_d2, valid_in_d3;
    reg               valid_rise_r;
    reg               rate_96_r;

    reg signed [15:0] di0 = 16'sd0, di1 = 16'sd0, di2 = 16'sd0, di3 = 16'sd0, di4 = 16'sd0;
    reg signed [15:0] di5 = 16'sd0, di6 = 16'sd0, di7 = 16'sd0, di8 = 16'sd0, di9 = 16'sd0;
    reg signed [15:0] dq0 = 16'sd0, dq1 = 16'sd0, dq2 = 16'sd0, dq3 = 16'sd0, dq4 = 16'sd0;
    reg signed [15:0] dq5 = 16'sd0, dq6 = 16'sd0, dq7 = 16'sd0, dq8 = 16'sd0, dq9 = 16'sd0;
    reg signed [15:0] ds0, ds1, ds2, ds3, ds4, ds5, ds6, ds7, ds8, ds9;
    reg signed [15:0] wl_init0, wl_init1, wl_init2, wl_init3, wl_init4;
    reg signed [15:0] wl0, wl1, wl2, wl3, wl4;
    reg signed [15:0] wr0, wr1, wr2, wr3, wr4;
    reg signed [15:0] cs0, cs1, cs2, cs3, cs4;

    /* 1-hot FSM states (0-LUT control enables & FF-to-FF sequencing) */
    reg st_idle;
    reg st_prep1, st_prep2, st_load;
    reg st_t0, st_t0b, st_t1, st_t2, st_t3, st_t4_a0;
    reg st_a1, st_a2, st_a3, st_a4, st_a5, st_a6_rnd, st_a7_rnd;
    reg st_scale, st_sat, st_out, st_out_i_r, st_out_q_r, st_hold;

    reg               ch;
    reg               odd_phase;
    reg               start_even_r;
    reg               start_odd_r;
    reg               timer_active;
    reg [15:0]        half_pre_ring;
    reg [4:0]         half_mid_ring;
    reg [7:0]         half_out_sr;
    reg               half_pre13_act_r;
    reg               half_mid_en_r;
    reg               half_mid4_pre11_r;
    reg               half_mid4_pre13_r;
    reg               half_out_en_r;
    reg               half_fire_r;
    reg               half_done_r;
    reg               acc_0_en;
    reg               acc_1_en;
    reg               acc_2_en;
    reg               acc_3_en;

    reg signed [15:0] tap_a, tap_b;
    reg signed [15:0] coeff_p, coeff_p2;
    reg [7:0]         pre_lo8;
    reg               pre_c;
    reg signed [8:0]  tap_a_hi9, tap_b_hi9;
    reg signed [15:0] pre_adder;
    reg signed [15:0] coeff;
    reg signed [15:0] mult_a_r;
    reg signed [15:0] mult_b_r;
    reg signed [31:0] mult_reg;
    reg [8:0]         acc_0 = 9'd0, acc_1 = 9'd0;
    reg [7:0]         acc_2 = 8'd0;
    reg               acc_0_c = 1'b0, acc_1_c = 1'b0, acc_2_c = 1'b0;
    reg signed [8:0]  acc_3 = 9'sd0;
    reg [8:0]         mult_mid_d1 = 9'd0;
    reg [7:0]         mult_hi2_d1 = 8'd0, mult_hi2_d2 = 8'd0;
    reg signed [8:0]  mult_hi3_d1 = 9'sd0, mult_hi3_d2 = 9'sd0, mult_hi3_d3 = 9'sd0;
    reg [8:0]         rnd_1 = 9'd0;
    reg               rnd_carry1 = 1'b0;
    reg [7:0]         rnd_2 = 8'd0;
    reg               rnd_carry2 = 1'b0;
    reg signed [21:0] scaled_acc_r = 22'sd0;
    reg               pos_ovf_r = 1'b0, neg_ovf_r = 1'b0;
    reg signed [15:0] i_hold = 16'sd0;

    wire signed [8:0] pre_hi9 = tap_a_hi9 + tap_b_hi9 + $signed({8'd0, pre_c});

    wire signed [15:0] sat_output = pos_ovf_r ?  16'sd32767 :
                                    neg_ovf_r ? -16'sd32768 :
                                    $signed(scaled_acc_r[15:0]);

    /* Reset-free, CE-free DSP pipeline allows yosys ice40_dsp to pack A_REG/B_REG/O_REG
       inside SB_MAC16 at full 61.44 MHz. */
    always @(posedge clk_61m) begin
        mult_a_r <= pre_adder;
        mult_b_r <= coeff;
        mult_reg <= mult_a_r * mult_b_r;
    end

    /* 1-LUT-per-stage pipelined tap/coeff feed (ds = ch mux, wl_init = odd_phase mux,
       wl/wr/cs = 3-input st_load mux). Reset-free feedforward registers cut async reset fanout. */
    always @(posedge clk_61m) begin
        ds0 <= ch ? dq0 : di0;
        ds1 <= ch ? dq1 : di1;
        ds2 <= ch ? dq2 : di2;
        ds3 <= ch ? dq3 : di3;
        ds4 <= ch ? dq4 : di4;
        ds5 <= ch ? dq5 : di5;
        ds6 <= ch ? dq6 : di6;
        ds7 <= ch ? dq7 : di7;
        ds8 <= ch ? dq8 : di8;
        ds9 <= ch ? dq9 : di9;

        wl_init0 <= odd_phase ? ds4 : 16'sd0;
        wl_init1 <= odd_phase ? ds3 : ds4;
        wl_init2 <= odd_phase ? ds2 : ds3;
        wl_init3 <= odd_phase ? ds1 : ds2;
        wl_init4 <= odd_phase ? ds0 : ds1;

        if (st_load) begin
            wl0 <= wl_init0; wl1 <= wl_init1; wl2 <= wl_init2; wl3 <= wl_init3; wl4 <= wl_init4;
            wr0 <= ds5;      wr1 <= ds6;      wr2 <= ds7;      wr3 <= ds8;      wr4 <= ds9;
            cs0 <= odd_phase ? H1 : H0;
            cs1 <= odd_phase ? H3 : H2;
            cs2 <= odd_phase ? H5 : H4;
            cs3 <= odd_phase ? H7 : H6;
            cs4 <= odd_phase ? H9 : H8;
        end else begin
            wl0 <= wl1; wl1 <= wl2; wl2 <= wl3; wl3 <= wl4; wl4 <= 16'sd0;
            wr0 <= wr1; wr1 <= wr2; wr2 <= wr3; wr3 <= wr4; wr4 <= 16'sd0;
            cs0 <= cs1; cs1 <= cs2; cs2 <= cs3; cs3 <= cs4; cs4 <= 16'sd0;
        end

        tap_a            <= wl0;
        tap_b            <= wr0;
        coeff_p          <= cs0;
        {pre_c, pre_lo8} <= {1'b0, tap_a[7:0]} + {1'b0, tap_b[7:0]};
        tap_a_hi9        <= {tap_a[15], tap_a[15:8]};
        tap_b_hi9        <= {tap_b[15], tap_b[15:8]};
        coeff_p2         <= coeff_p;
        pre_adder        <= $signed({pre_hi9, pre_lo8[7:1]});
        coeff            <= coeff_p2;
        mult_mid_d1      <= mult_reg[17:9];
        mult_hi2_d1      <= mult_reg[25:18];
        mult_hi2_d2      <= mult_hi2_d1;
        mult_hi3_d1      <= {{3{mult_reg[31]}}, mult_reg[31:26]};
        mult_hi3_d2      <= mult_hi3_d1;
        mult_hi3_d3      <= mult_hi3_d2;
        /* Pipelined 8+9-bit input rounding + 10-tap delay line (reset-free) */
        {i_rnd_c, i_rnd_lo8} <= {1'b0, i_in[15:8]} + {8'd0, i_in[7]};
        i_in_hi9             <= {i_in[23], i_in[23:16]};
        i_rnd_hi9_r          <= i_in_hi9 + $signed({8'd0, i_rnd_c});
        i_rnd_lo8_d          <= i_rnd_lo8;
        {q_rnd_c, q_rnd_lo8} <= {1'b0, q_in[15:8]} + {8'd0, q_in[7]};
        q_in_hi9             <= {q_in[23], q_in[23:16]};
        q_rnd_hi9_r          <= q_in_hi9 + $signed({8'd0, q_rnd_c});
        q_rnd_lo8_d          <= q_rnd_lo8;
        i_q16_r              <= (!i_rnd_hi9_r[8] && i_rnd_hi9_r[7]) ? 16'sd32767 : $signed({i_rnd_hi9_r[7:0], i_rnd_lo8_d});
        q_q16_r              <= (!q_rnd_hi9_r[8] && q_rnd_hi9_r[7]) ? 16'sd32767 : $signed({q_rnd_hi9_r[7:0], q_rnd_lo8_d});

        if (valid_rise_r) begin
            di0 <= i_q16_r;
            di1 <= di0; di2 <= di1; di3 <= di2; di4 <= di3;
            di5 <= di4; di6 <= di5; di7 <= di6; di8 <= di7; di9 <= di8;
            dq0 <= q_q16_r;
            dq1 <= dq0; dq2 <= dq1; dq3 <= dq2; dq4 <= dq3;
            dq5 <= dq4; dq6 <= dq5; dq7 <= dq6; dq8 <= dq7; dq9 <= dq8;
        end

        /* Split 9+9+8+9-bit multiply-accumulate (max 9-bit carry chains, reset-free) */
        if (st_load) begin
            acc_0   <= 9'd0;
            acc_1   <= 9'd0;
            acc_2   <= 8'd0;
            acc_0_c <= 1'b0;
            acc_1_c <= 1'b0;
            acc_2_c <= 1'b0;
            acc_3   <= 9'sd0;
        end else begin
            if (acc_0_en)
                {acc_0_c, acc_0} <= {1'b0, acc_0} + {1'b0, mult_reg[8:0]};
            if (acc_1_en)
                {acc_1_c, acc_1} <= {1'b0, acc_1} + {1'b0, mult_mid_d1} + {9'd0, acc_0_c};
            if (acc_2_en)
                {acc_2_c, acc_2} <= {1'b0, acc_2} + {1'b0, mult_hi2_d2} + {8'd0, acc_1_c};
            if (acc_3_en)
                acc_3 <= acc_3 + mult_hi3_d3 + $signed({8'd0, acc_2_c});
        end

        {rnd_carry1, rnd_1} <= {1'b0, acc_1} + 10'd8;
        {rnd_carry2, rnd_2} <= {1'b0, acc_2} + {8'd0, rnd_carry1};
        scaled_acc_r        <= {acc_3 + $signed({8'd0, rnd_carry2}), rnd_2, rnd_1[8:4]};
        pos_ovf_r           <= (~scaled_acc_r[21]) && (|scaled_acc_r[20:15]);
        neg_ovf_r           <= (scaled_acc_r[21])  && (~&scaled_acc_r[20:15]);
        if (st_out_i_r)
            i_hold <= sat_output;
    end

    wire start_even_pre = st_idle &&  valid_rise_r;
    wire start_odd_pre  = st_idle && !valid_rise_r && half_done_r;

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            valid_in_d1  <= 1'b0;
            valid_in_d2  <= 1'b0;
            valid_in_d3  <= 1'b0;
            valid_rise_r <= 1'b0;
            rate_96_r    <= 1'b0;
            st_idle      <= 1'b1;
            st_prep1     <= 1'b0;
            st_prep2     <= 1'b0;
            st_load      <= 1'b0;
            st_t0        <= 1'b0;
            st_t0b       <= 1'b0;
            st_t1        <= 1'b0;
            st_t2        <= 1'b0;
            st_t3        <= 1'b0;
            st_t4_a0     <= 1'b0;
            st_a1        <= 1'b0;
            st_a2        <= 1'b0;
            st_a3        <= 1'b0;
            st_a4        <= 1'b0;
            st_a5        <= 1'b0;
            st_a6_rnd    <= 1'b0;
            st_a7_rnd    <= 1'b0;
            st_scale     <= 1'b0;
            st_sat       <= 1'b0;
            st_out       <= 1'b0;
            st_out_i_r   <= 1'b0;
            st_out_q_r   <= 1'b0;
            st_hold      <= 1'b0;
            ch              <= 1'b0;
            odd_phase       <= 1'b0;
            start_even_r    <= 1'b0;
            start_odd_r     <= 1'b0;
            timer_active      <= 1'b0;
            half_pre_ring     <= 16'h0001;
            half_mid_ring     <= 5'b00001;
            half_out_sr       <= 8'd0;
            half_pre13_act_r  <= 1'b0;
            half_mid_en_r     <= 1'b0;
            half_mid4_pre11_r <= 1'b0;
            half_mid4_pre13_r <= 1'b0;
            half_out_en_r     <= 1'b0;
            half_fire_r       <= 1'b0;
            half_done_r       <= 1'b0;
            acc_0_en        <= 1'b0;
            acc_1_en        <= 1'b0;
            acc_2_en        <= 1'b0;
            acc_3_en        <= 1'b0;
            i_out        <= 16'sd0;
            q_out        <= 16'sd0;
            valid_out    <= 1'b0;
        end else begin
            valid_in_d1  <= valid_in;
            valid_in_d2  <= valid_in_d1;
            valid_in_d3  <= valid_in_d2;
            valid_rise_r <= valid_in_d2 && !valid_in_d3;
            rate_96_r    <= rate_select;

            start_even_r      <= start_even_pre;
            start_odd_r       <= start_odd_pre;

            /* Carry-free 16x5x{4,8} one-hot half-sample timer (1-LUT .CEN / D depth) */
            timer_active      <= start_even_r || (!half_fire_r && timer_active);
            half_done_r       <= !(start_even_r || start_odd_r) && (half_done_r || half_fire_r);
            half_pre13_act_r  <= timer_active && half_pre_ring[13];
            half_mid_en_r     <= !start_even_r && half_pre13_act_r;
            half_mid4_pre11_r <= timer_active && half_mid_ring[4] && half_pre_ring[11];
            half_mid4_pre13_r <= timer_active && half_mid_ring[4] && half_pre_ring[13];
            half_out_en_r     <= !start_even_r && half_mid4_pre13_r;
            half_fire_r       <= !start_even_r && half_out_sr[0] && half_mid4_pre11_r;

            if (start_even_r) begin
                half_pre_ring <= 16'h0001;
                half_mid_ring <= 5'b00001;
                half_out_sr   <= rate_96_r ? 8'b0000_1000 : 8'b1000_0000;
            end else begin
                if (timer_active)
                    half_pre_ring <= {half_pre_ring[14:0], half_pre_ring[15]};
                if (half_mid_en_r)
                    half_mid_ring <= {half_mid_ring[3:0], half_mid_ring[4]};
                if (half_out_en_r)
                    half_out_sr <= {1'b0, half_out_sr[7:1]};
            end

            /* 1-hot FSM sequencing */
            st_idle    <= (st_idle && !start_even_pre && !start_odd_pre) || st_hold;
            st_prep1   <= start_even_r || start_odd_r || st_out_i_r;
            st_prep2   <= st_prep1;
            st_load    <= st_prep2;
            st_t0      <= st_load;
            st_t0b     <= st_t0;
            st_t1      <= st_t0b;
            st_t2      <= st_t1;
            st_t3      <= st_t2;
            st_t4_a0   <= st_t3;
            st_a1      <= st_t4_a0;
            st_a2      <= st_a1;
            st_a3      <= st_a2;
            st_a4      <= st_a3;
            st_a5      <= st_a4;
            st_a6_rnd  <= st_a5;
            st_a7_rnd  <= st_a6_rnd;
            st_scale   <= st_a7_rnd;
            st_sat     <= st_scale;
            st_out     <= st_sat;
            st_out_i_r <= st_sat && !ch;
            st_out_q_r <= st_sat && ch;
            st_hold    <= st_out_q_r;

            if (start_even_r) begin
                ch        <= 1'b0;
                odd_phase <= 1'b0;
            end else if (start_odd_r) begin
                ch        <= 1'b0;
                odd_phase <= 1'b1;
            end else if (st_out_i_r) begin
                ch        <= 1'b1;
            end

            /* Pre-registered accumulator enables */
            if (st_t3)
                acc_0_en <= 1'b1;
            else if (st_a4)
                acc_0_en <= 1'b0;

            if (st_t4_a0)
                acc_1_en <= 1'b1;
            else if (st_a5)
                acc_1_en <= 1'b0;

            if (st_a1)
                acc_2_en <= 1'b1;
            else if (st_a6_rnd)
                acc_2_en <= 1'b0;

            if (st_a2)
                acc_3_en <= 1'b1;
            else if (st_a7_rnd)
                acc_3_en <= 1'b0;

            /* Accumulator & rounding moved to reset-free block above */
            if (st_out_q_r) begin
                i_out <= i_hold;
                q_out <= sat_output;
            end

            /* Hold valid_out high for 2 clk_61m cycles so 30.72 MHz ce_30m CIC captures it once */
            valid_out <= st_out_q_r || st_hold;
        end
    end
endmodule

module tx_cic_interp_61m #(
    parameter integer INTERNAL_WIDTH = 34
) (
    input  wire               clk_61m,
    input  wire               ce_30m,
    input  wire               reset_n,
    input  wire               rate_select, // 0: R=320 (48k), 1: R=160 (96k)
    input  wire signed [15:0] data_in,
    input  wire               valid_in,
    output reg  signed [15:0] data_out
);
    reg signed [15:0] comb_in_r = 16'sd0;
    reg               comb_start_r;
    reg               comb_st1, comb_st2, comb_st3;
    reg               comb_w0, comb_w1, comb_w2, comb_w3, comb_step3;
    reg               comb_en_load_r, comb_en_any_r;
    reg               comb_en3_st1_r, comb_en3_st2_r, comb_en3_st3_r;
    reg signed [15:0] comb_d1 = 16'sd0;
    reg signed [16:0] comb_d2 = 17'sd0;
    reg signed [17:0] comb_d3 = 18'sd0;
    reg [18:0]        comb_a = 19'd0, comb_b_inv = 19'd0, comb_res = 19'd0;
    reg               comb_c0 = 1'b0, comb_c1 = 1'b0, comb_c2 = 1'b0;
    reg signed [18:0] stuffed_sample_r = 19'sd0;

    reg [7:0]         i1_a, i2_a, i3_a;
    reg [7:0]         i1_b, i2_b, i3_b;
    reg [8:0]         i1_c, i2_c, i3_c;
    reg [8:0]         i1_d, i2_d, i3_d;
    reg               c1a, c2a, c3a;
    reg               c1b, c2b, c3b;
    reg               c1c, c2c, c3c;
    reg [7:0]         in_b_d1 = 8'd0;
    reg [8:0]         in_c_d1 = 9'd0, in_c_d2 = 9'd0;
    reg               in_sign_d1 = 1'b0, in_sign_d2 = 1'b0, in_sign_d3 = 1'b0;
    reg               i3_b_top_d1 = 1'b0, i3_b_top_d2 = 1'b0;
    reg [8:0]         i3_c_d1 = 9'd0;
    reg signed [15:0] raw_slice_r = 16'sd0;
    reg [7:0]         norm_lo8_r = 8'd0;
    reg               norm_c_r = 1'b0;
    reg signed [8:0]  norm_a_hi9 = 9'sd0, norm_b_hi9 = 9'sd0;
    reg signed [8:0]  norm_hi9_r = 9'sd0;
    reg signed [16:0] norm_17_r = 17'sd0;

    /* Two-cycle pipelined 8+9-bit 5/4 boost + 2-bit MSB saturation (max 9-bit carry) */
    wire signed [15:0] sat_16 = (!norm_17_r[16] &&  norm_17_r[15]) ?  16'sd32767 :
                                ( norm_17_r[16] && !norm_17_r[15]) ? -16'sd32768 :
                                $signed(norm_17_r[15:0]);

    /* Synchronous reset clears comb/pipeline registers without adding async-reset fanout,
       ensuring rate-change resets or reset_n pulses leave zero stale comb/DC state. */
    always @(posedge clk_61m) begin
        if (!reset_n) begin
            comb_in_r        <= 16'sd0;
            comb_d1          <= 16'sd0;
            comb_d2          <= 17'sd0;
            comb_d3          <= 18'sd0;
            comb_a           <= 19'd0;
            comb_b_inv       <= 19'h7FFFF;
            comb_c0          <= 1'b1;
            comb_c1          <= 1'b1;
            comb_c2          <= 1'b1;
            comb_res         <= 19'd0;
            stuffed_sample_r <= 19'sd0;
            in_b_d1          <= 8'd0;
            in_c_d1          <= 9'd0;
            in_c_d2          <= 9'd0;
            in_sign_d1       <= 1'b0;
            in_sign_d2       <= 1'b0;
            in_sign_d3       <= 1'b0;
            i3_b_top_d1      <= 1'b0;
            i3_b_top_d2      <= 1'b0;
            i3_c_d1          <= 9'd0;
            raw_slice_r      <= 16'sd0;
            norm_lo8_r       <= 8'd0;
            norm_c_r         <= 1'b0;
            norm_a_hi9       <= 9'sd0;
            norm_b_hi9       <= 9'sd0;
            norm_hi9_r       <= 9'sd0;
            norm_17_r        <= 17'sd0;
        end else begin
            if (comb_en_any_r) begin
                comb_a     <= comb_en_load_r ? {{3{comb_in_r[15]}}, comb_in_r} : comb_res;
                comb_b_inv <= comb_en_load_r ? ~{{3{comb_d1[15]}}, comb_d1} :
                              comb_en3_st1_r ? ~{{2{comb_d2[16]}}, comb_d2} :
                                               ~{comb_d3[17], comb_d3};
            end

            if (comb_en_load_r)
                comb_d1 <= comb_in_r;
            else if (comb_en3_st1_r)
                comb_d2 <= $signed(comb_res[16:0]);
            else if (comb_en3_st2_r)
                comb_d3 <= $signed(comb_res[17:0]);

            {comb_c0, comb_res[4:0]}   <= {1'b0, comb_a[4:0]}   + {1'b0, comb_b_inv[4:0]}   + 6'd1;
            {comb_c1, comb_res[9:5]}   <= {1'b0, comb_a[9:5]}   + {1'b0, comb_b_inv[9:5]}   + {5'd0, comb_c0};
            {comb_c2, comb_res[14:10]} <= {1'b0, comb_a[14:10]} + {1'b0, comb_b_inv[14:10]} + {5'd0, comb_c1};
            comb_res[18:15]            <= comb_a[18:15] + comb_b_inv[18:15] + {3'd0, comb_c2};

            norm_hi9_r <= norm_a_hi9 + norm_b_hi9 + $signed({8'd0, norm_c_r});

            if (ce_30m) begin
                if (valid_in)
                    comb_in_r <= data_in;

                stuffed_sample_r <= comb_en3_st3_r ? $signed(comb_res) : 19'sd0;

                in_b_d1     <= stuffed_sample_r[15:8];
                in_c_d1     <= {{6{stuffed_sample_r[18]}}, stuffed_sample_r[18:16]};
                in_c_d2     <= in_c_d1;
                in_sign_d1  <= stuffed_sample_r[18];
                in_sign_d2  <= in_sign_d1;
                in_sign_d3  <= in_sign_d2;

                i3_b_top_d1 <= i3_b[7];
                i3_b_top_d2 <= i3_b_top_d1;
                i3_c_d1     <= i3_c;

                raw_slice_r             <= rate_select ? $signed({i3_d[5:0], i3_c_d1, i3_b_top_d2}) : $signed({i3_d[7:0], i3_c_d1[8:1]});
                {norm_c_r, norm_lo8_r}  <= {1'b0, raw_slice_r[7:0]} + {1'b0, raw_slice_r[9:2]};
                norm_a_hi9              <= {raw_slice_r[15], raw_slice_r[15:8]};
                norm_b_hi9              <= {{3{raw_slice_r[15]}}, raw_slice_r[15:10]};
                norm_17_r               <= {norm_hi9_r, norm_lo8_r};
            end
        end
    end

    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n) begin
            comb_start_r     <= 1'b0;
            comb_st1         <= 1'b0;
            comb_st2         <= 1'b0;
            comb_st3         <= 1'b0;
            comb_w0          <= 1'b0;
            comb_w1          <= 1'b0;
            comb_w2          <= 1'b0;
            comb_w3          <= 1'b0;
            comb_step3       <= 1'b0;
            comb_en_load_r   <= 1'b0;
            comb_en_any_r    <= 1'b0;
            comb_en3_st1_r   <= 1'b0;
            comb_en3_st2_r   <= 1'b0;
            comb_en3_st3_r   <= 1'b0;
            i1_a <= 8'd0; i2_a <= 8'd0; i3_a <= 8'd0;
            i1_b <= 8'd0; i2_b <= 8'd0; i3_b <= 8'd0;
            i1_c <= 9'd0; i2_c <= 9'd0; i3_c <= 9'd0;
            i1_d <= 9'd0; i2_d <= 9'd0; i3_d <= 9'd0;
            c1a <= 1'b0; c2a <= 1'b0; c3a <= 1'b0;
            c1b <= 1'b0; c2b <= 1'b0; c3b <= 1'b0;
            c1c <= 1'b0; c2c <= 1'b0; c3c <= 1'b0;
            data_out         <= 16'sd0;
        end else begin
            /* Pre-decode 1-hot comb enables on !ce_30m for 0-LUT .CEN on the next cycle */
            comb_en_load_r <= !ce_30m && comb_start_r;
            comb_en_any_r  <= !ce_30m && (comb_start_r || (comb_step3 && (comb_st1 || comb_st2)));
            comb_en3_st1_r <= !ce_30m && comb_step3 && comb_st1;
            comb_en3_st2_r <= !ce_30m && comb_step3 && comb_st2;
            comb_en3_st3_r <= !ce_30m && comb_step3 && comb_st3;

            if (comb_en_load_r) begin
                comb_st1 <= 1'b1;
                comb_st2 <= 1'b0;
                comb_st3 <= 1'b0;
            end else if (comb_en3_st1_r) begin
                comb_st1 <= 1'b0;
                comb_st2 <= 1'b1;
            end else if (comb_en3_st2_r) begin
                comb_st2 <= 1'b0;
                comb_st3 <= 1'b1;
            end else if (comb_en3_st3_r) begin
                comb_st3 <= 1'b0;
            end

            comb_w0    <= comb_en_any_r;
            comb_w1    <= comb_w0;
            comb_w2    <= comb_w1;
            comb_w3    <= comb_w2;
            comb_step3 <= !(comb_en3_st1_r || comb_en3_st2_r || comb_en3_st3_r) && (comb_step3 || comb_w3);

            if (ce_30m) begin
                comb_start_r <= valid_in;

                {c1a, i1_a} <= {1'b0, i1_a} + {1'b0, stuffed_sample_r[7:0]};
                {c1b, i1_b} <= {1'b0, i1_b} + {1'b0, in_b_d1} + {8'd0, c1a};
                {c1c, i1_c} <= {1'b0, i1_c} + {1'b0, in_c_d2} + {9'd0, c1b};
                i1_d        <= i1_d + {9{in_sign_d3}} + {8'd0, c1c};

                {c2a, i2_a} <= {1'b0, i2_a} + {1'b0, i1_a};
                {c2b, i2_b} <= {1'b0, i2_b} + {1'b0, i1_b} + {8'd0, c2a};
                {c2c, i2_c} <= {1'b0, i2_c} + {1'b0, i1_c} + {9'd0, c2b};
                i2_d        <= i2_d + i1_d + {8'd0, c2c};

                {c3a, i3_a} <= {1'b0, i3_a} + {1'b0, i2_a};
                {c3b, i3_b} <= {1'b0, i3_b} + {1'b0, i2_b} + {8'd0, c3a};
                {c3c, i3_c} <= {1'b0, i3_c} + {1'b0, i2_c} + {9'd0, c3b};
                i3_d        <= i3_d + i2_d + {8'd0, c3c};

                data_out <= sat_16;
            end
        end
    end
endmodule
