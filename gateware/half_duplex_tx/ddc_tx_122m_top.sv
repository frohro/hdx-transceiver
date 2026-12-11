`timescale 1ns/1ps

//=============================================================================
// Module: ddc_tx_122m_top
// Description: Half-Duplex 61.44 MSPS SDR DUC Transmitter for Dev-iCE iCE40UP5K-SG48.
//              Uses tx_122m.pcf (Pin 35 / adc_data[7] omitted to unlock the
//              UP5K PLL) and SB_PLL40_CORE:
//                - clk (Pin 37, 30.720 MHz) -> REFERENCECLK ONLY
//                - PLLOUTCORE -> SB_GB -> clk_61m (61.440 MHz) single global clock
//              Drives the MS9708 DAC at 61.44 MSPS SDR via registered SB_IO on
//              dac_data[7:0] (posedge clk_61m) and inverted-phase SB_IO DDR clock
//              on dac_clk (negedge clk_61m rising edge: 8.14 ns setup/hold/PW),
//              pushing the 20m (14.050 MHz) first Nyquist image up to 47.39 MHz.
//=============================================================================

module ddc_tx_122m_top (
    input  wire       clk,
    output wire       adc_clk,
    output wire       dac_clk,
    output wire [7:0] dac_data,
    output wire       spi_miso,
    input  wire       spi_mosi,
    input  wire       spi_sck,
    input  wire       spi_cs,
    output wire       i2s_bck,
    output wire       i2s_ws,
    output wire       i2s_rx_data,
    input  wire       i2s_tx_data,
    output wire       fpga_int,
    input  wire       encoder_a,
    input  wire       encoder_b,
    input  wire       encoder_button,
    input  wire [3:0] pmod,
    output wire       led_red,
    output wire       led_yellow,
    output wire       led_green
);
    /* SB_PLL40_CORE:
       - Default (verified 61.44 MSPS SDR): DIVQ=4 -> clk_61m = 61.44 MHz.
       - Experimental (-DDAC_DDR_122M=1, 122.88 MSPS DDR): DIVQ=3 -> clk_122m = 122.88 MHz,
         divided by 2 in fabric toggle FF -> SB_GB -> clk_61m = 61.44 MHz.
       Using PLLOUTCORE -> SB_GB avoids Port B, which shares GBIN1 / Pin 37. */
`ifdef DAC_DDR_122M
    (* keep *) wire clk_122m;
    localparam [2:0] PLL_DIVQ = 3'b011;
`else
    localparam [2:0] PLL_DIVQ = 3'b100;
`endif
    (* keep *) wire clk_61m;
    wire            pll_out_core;
    wire            pll_lock;

    SB_PLL40_CORE #(
        .FEEDBACK_PATH("SIMPLE"),
        .DELAY_ADJUSTMENT_MODE_FEEDBACK("FIXED"),
        .DELAY_ADJUSTMENT_MODE_RELATIVE("FIXED"),
        .PLLOUT_SELECT("GENCLK"),
        .SHIFTREG_DIV_MODE(2'b00),
        .FDA_FEEDBACK(4'b0000),
        .FDA_RELATIVE(4'b0000),
        .DIVR(4'b0000),
        .DIVF(7'b0011111),
        .DIVQ(PLL_DIVQ),
        .FILTER_RANGE(3'b011)
    ) u_pll (
        .REFERENCECLK   (clk),
        .PLLOUTCORE     (pll_out_core),
        .PLLOUTGLOBAL   (),
        .EXTFEEDBACK    (1'b0),
        .DYNAMICDELAY   (8'd0),
        .LOCK           (pll_lock),
        .BYPASS         (1'b0),
        .RESETB         (1'b1),
        .LATCHINPUTVALUE(1'b0),
        .SDO            (),
        .SDI            (1'b0),
        .SCLK           (1'b0)
    );

`ifdef DAC_DDR_122M
    SB_GB u_gb_122m (
        .USER_SIGNAL_TO_GLOBAL_BUFFER(pll_out_core),
        .GLOBAL_BUFFER_OUTPUT        (clk_122m)
    );

    reg clk_61m_div = 1'b0;
    always @(posedge clk_122m) begin
        clk_61m_div <= ~clk_61m_div;
    end

    SB_GB u_gb_61m (
        .USER_SIGNAL_TO_GLOBAL_BUFFER(clk_61m_div),
        .GLOBAL_BUFFER_OUTPUT        (clk_61m)
    );
`else
    SB_GB u_gb_61m (
        .USER_SIGNAL_TO_GLOBAL_BUFFER(pll_out_core),
        .GLOBAL_BUFFER_OUTPUT        (clk_61m)
    );
`endif

    /* Power-on reset held until PLL locks + 256 cycles on clk_61m (registered glitch-free).
       Extra lock_s3/lock_stat_r and por_done_r stages keep X1/Y30 lock_s1 placement and
       the global reset buffer off the POR counter critical path. */
    reg       lock_s1 = 1'b0;
    reg       lock_s2 = 1'b0;
    reg       lock_s3 = 1'b0;
    reg       lock_stat_r = 1'b0;
    reg [8:0] por_cnt = 9'd0;
    reg       por_done_r = 1'b0;
    reg       internal_rst_n = 1'b0;

    always @(posedge clk_61m) begin
        lock_s1        <= pll_lock;
        lock_s2        <= lock_s1;
        lock_s3        <= lock_s2;
        lock_stat_r    <= lock_s3;
        if (!lock_s3) begin
            por_cnt    <= 9'd0;
            por_done_r <= 1'b0;
        end else begin
            if (!por_cnt[8])
                por_cnt <= por_cnt + 9'd1;
            por_done_r <= por_cnt[8];
        end
        internal_rst_n <= por_done_r;
    end

    /* Synchronous 30.72 MHz clock-enable toggle inside clk_61m */
    reg ce_30m = 1'b0;
    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n)
            ce_30m <= 1'b0;
        else
            ce_30m <= ~ce_30m;
    end

    wire        cmd_freq_valid;
    wire [31:0] cmd_freq_val;
    wire        cmd_rate_valid;
    wire [31:0] cmd_rate_val;
    wire        cmd_clear_otr;
    wire        cmd_tx_ctrl_valid;
    wire [31:0] cmd_tx_ctrl_val;
    wire        cmd_tx_gain_valid;
    wire [31:0] cmd_tx_gain_val;
    wire        cmd_tx_freq_valid;
    wire [31:0] cmd_tx_freq_val;
    wire        unused_r, unused_y, unused_g;

    reg        rate_select_reg    = 1'b0;
    reg [2:0]  rate_change_cnt    = 3'd0;
    reg        dsp_rst_n          = 1'b0;
    reg        cmd_rate_valid_d1  = 1'b0;
    reg        cmd_rate_valid_d2  = 1'b0;
    reg        cmd_rate_96k_b0_r  = 1'b0;
    reg        cmd_rate_96k_b1_r  = 1'b0;
    reg        cmd_rate_1_b0_r    = 1'b0;
    reg        cmd_rate_0_b1_r    = 1'b0;
    reg        cmd_rate_1_b2_r    = 1'b0;
    reg        cmd_rate_0_b2_r    = 1'b0;
    reg        cmd_rate_0_b3_r    = 1'b0;
    reg        cmd_rate_is_96_r   = 1'b0;
    reg        tx_en_reg          = 1'b0;
    reg [1:0]  tx_mode_reg        = 2'd0;
    reg        cw_key_reg         = 1'b0;
    reg [7:0]  tx_gain_reg        = 8'hFF;
    reg        spi_trig_r         = 1'b0;
    reg        ws_led_d1          = 1'b0;
    reg        ws_led_rise        = 1'b0;
    reg [6:0]  spi_led_pre7       = 7'd0;
    reg        spi_led_pre_zero_r = 1'b0;
    reg        spi_led_tick2_r    = 1'b0;
    reg [6:0]  spi_led_cnt7       = 7'd0;
    reg        spi_led_cnt_zero_r = 1'b0;
    reg        spi_led_done_r     = 1'b0;
    reg        spi_led_active     = 1'b0;

    reg [7:0]  spi_rx_count       = 8'd0;
    reg [31:0] fpga_status_word   = 32'hA500FF00;

    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n) begin
            rate_select_reg    <= 1'b0;
            rate_change_cnt    <= 3'd0;
            dsp_rst_n          <= 1'b0;
            cmd_rate_valid_d1  <= 1'b0;
            cmd_rate_valid_d2  <= 1'b0;
            cmd_rate_96k_b0_r  <= 1'b0;
            cmd_rate_96k_b1_r  <= 1'b0;
            cmd_rate_1_b0_r    <= 1'b0;
            cmd_rate_0_b1_r    <= 1'b0;
            cmd_rate_1_b2_r    <= 1'b0;
            cmd_rate_0_b2_r    <= 1'b0;
            cmd_rate_0_b3_r    <= 1'b0;
            cmd_rate_is_96_r   <= 1'b0;
            tx_en_reg          <= 1'b0;
            tx_mode_reg        <= 2'd0;
            cw_key_reg         <= 1'b0;
            tx_gain_reg        <= 8'hFF;
            spi_trig_r         <= 1'b0;
            spi_rx_count       <= 8'd0;
        end else begin
            cmd_rate_valid_d1 <= cmd_rate_valid;
            cmd_rate_valid_d2 <= cmd_rate_valid_d1;
            cmd_rate_96k_b0_r <= (cmd_rate_val[7:0]   == 8'h00);
            cmd_rate_96k_b1_r <= (cmd_rate_val[15:8]  == 8'h77);
            cmd_rate_1_b0_r   <= (cmd_rate_val[7:0]   == 8'h01);
            cmd_rate_0_b1_r   <= (cmd_rate_val[15:8]  == 8'h00);
            cmd_rate_1_b2_r   <= (cmd_rate_val[23:16] == 8'h01);
            cmd_rate_0_b2_r   <= (cmd_rate_val[23:16] == 8'h00);
            cmd_rate_0_b3_r   <= (cmd_rate_val[31:24] == 8'h00);
            cmd_rate_is_96_r  <= cmd_rate_0_b3_r &&
                                 ((cmd_rate_1_b2_r && cmd_rate_96k_b1_r && cmd_rate_96k_b0_r) ||
                                  (cmd_rate_0_b2_r && cmd_rate_0_b1_r   && cmd_rate_1_b0_r));
            if (cmd_rate_valid_d2) begin
                if (cmd_rate_is_96_r != rate_select_reg)
                    rate_change_cnt <= 3'd7;
                rate_select_reg <= cmd_rate_is_96_r;
            end else if (rate_change_cnt != 3'd0) begin
                rate_change_cnt <= rate_change_cnt - 3'd1;
            end
            dsp_rst_n <= (rate_change_cnt == 3'd0);
            if (cmd_tx_ctrl_valid) begin
                tx_en_reg   <= cmd_tx_ctrl_val[0];
                tx_mode_reg <= cmd_tx_ctrl_val[2:1];
                cw_key_reg  <= cmd_tx_ctrl_val[3];
            end
            if (cmd_tx_gain_valid)
                tx_gain_reg <= cmd_tx_gain_val[7:0];

            spi_trig_r <= cmd_freq_valid || cmd_tx_freq_valid || cmd_rate_valid ||
                          cmd_tx_ctrl_valid || cmd_tx_gain_valid;

            if (spi_trig_r)
                spi_rx_count <= spi_rx_count + 8'd1;
        end
    end

    /* 7+7-bit (~341 ms @ 48k / 170 ms @ 96k) SPI activity LED stretcher off i2s_ws */
    always @(posedge clk_61m) begin
        ws_led_d1          <= i2s_ws;
        ws_led_rise        <= i2s_ws && !ws_led_d1;
        spi_led_pre_zero_r <= (spi_led_pre7 == 7'd0);
        spi_led_tick2_r    <= ws_led_rise && spi_led_active && spi_led_pre_zero_r;
        spi_led_cnt_zero_r <= (spi_led_cnt7 == 7'd0);
        spi_led_done_r     <= spi_led_tick2_r && spi_led_cnt_zero_r;

        if (spi_trig_r) begin
            spi_led_pre7   <= 7'h7F;
            spi_led_cnt7   <= 7'h7F;
            spi_led_active <= 1'b1;
        end else begin
            if (ws_led_rise)
                spi_led_pre7 <= spi_led_pre7 - 7'd1;
            if (spi_led_tick2_r)
                spi_led_cnt7 <= spi_led_cnt7 - 7'd1;
            if (spi_led_done_r)
                spi_led_active <= 1'b0;
        end
    end

    /* Reuse verified spi_cmd_parser cleanly in clk_61m domain (2-FF toggle sync) */
    spi_cmd_parser parser (
        .clk_30m           (clk_61m),
        .reset_n           (internal_rst_n),
        .spi_sck           (spi_sck),
        .spi_csn           (spi_cs),
        .spi_mosi          (spi_mosi),
        .spi_miso          (spi_miso),
        .status_word       (fpga_status_word),
        .cmd_freq_valid    (cmd_freq_valid),
        .cmd_freq_val      (cmd_freq_val),
        .cmd_rate_valid    (cmd_rate_valid),
        .cmd_rate_val      (cmd_rate_val),
        .cmd_clear_otr     (cmd_clear_otr),
        .cmd_tx_ctrl_valid (cmd_tx_ctrl_valid),
        .cmd_tx_ctrl_val   (cmd_tx_ctrl_val),
        .cmd_tx_gain_valid (cmd_tx_gain_valid),
        .cmd_tx_gain_val   (cmd_tx_gain_val),
        .cmd_tx_freq_valid (cmd_tx_freq_valid),
        .cmd_tx_freq_val   (cmd_tx_freq_val),
        .led_red           (unused_r),
        .led_yellow        (unused_y),
        .led_green         (unused_g)
    );

    i2s_clock_master_61m u_clock_master (
        .clk_61m (clk_61m),
        .ce_30m  (ce_30m),
        .reset_n (dsp_rst_n),
        .rate_96 (rate_select_reg),
        .i2s_bck (i2s_bck),
        .i2s_ws  (i2s_ws)
    );

    wire signed [23:0] i2s_i, i2s_q;
    wire               i2s_sample_valid;

    i2s_slave_rx_61m u_slave_rx (
        .clk_61m      (clk_61m),
        .ce_30m       (ce_30m),
        .reset_n      (dsp_rst_n),
        .i2s_bck      (i2s_bck),
        .i2s_ws       (i2s_ws),
        .i2s_tx_data  (i2s_tx_data),
        .sample_i     (i2s_i),
        .sample_q     (i2s_q),
        .sample_valid (i2s_sample_valid)
    );

    wire signed [15:0] fir_i, fir_q;
    wire               fir_valid;

    tx_fir_interp_61m u_fir (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (dsp_rst_n),
        .rate_select (rate_select_reg),
        .i_in        (i2s_i),
        .q_in        (i2s_q),
        .valid_in    (i2s_sample_valid),
        .i_out       (fir_i),
        .q_out       (fir_q),
        .valid_out   (fir_valid)
    );

    wire signed [15:0] cic_i, cic_q;

    tx_cic_interp_61m u_cic_i (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (dsp_rst_n),
        .rate_select (rate_select_reg),
        .data_in     (fir_i),
        .valid_in    (fir_valid),
        .data_out    (cic_i)
    );

    tx_cic_interp_61m u_cic_q (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (dsp_rst_n),
        .rate_select (rate_select_reg),
        .data_in     (fir_q),
        .valid_in    (fir_valid),
        .data_out    (cic_q)
    );

    /* Supports both stored TX mode (0x01) and DFU split TXFREQ mode (0x07) */
    reg        tx_freq_nz_lo_r = 1'b0;
    reg        tx_freq_nz_hi_r = 1'b0;
    reg        tx_freq_nz_r    = 1'b0;
    reg [31:0] cmd_tx_freq_d1  = 32'd0, cmd_tx_freq_d2 = 32'd0;
    reg [31:0] cmd_freq_d1     = 32'd0, cmd_freq_d2    = 32'd0;
    reg [31:0] active_tx_fcw   = 32'd0;
    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n) begin
            tx_freq_nz_lo_r <= 1'b0;
            tx_freq_nz_hi_r <= 1'b0;
            tx_freq_nz_r    <= 1'b0;
            cmd_tx_freq_d1  <= 32'd0;
            cmd_tx_freq_d2  <= 32'd0;
            cmd_freq_d1     <= 32'd0;
            cmd_freq_d2     <= 32'd0;
            active_tx_fcw   <= 32'd0;
        end else begin
            tx_freq_nz_lo_r <= |cmd_tx_freq_val[15:0];
            tx_freq_nz_hi_r <= |cmd_tx_freq_val[31:16];
            tx_freq_nz_r    <= tx_freq_nz_lo_r || tx_freq_nz_hi_r;
            cmd_tx_freq_d1  <= cmd_tx_freq_val;
            cmd_tx_freq_d2  <= cmd_tx_freq_d1;
            cmd_freq_d1     <= cmd_freq_val;
            cmd_freq_d2     <= cmd_freq_d1;
            active_tx_fcw   <= tx_freq_nz_r ? cmd_tx_freq_d2 : cmd_freq_d2;
        end
    end

    wire signed [7:0] nco_sin_e, nco_cos_e, nco_sin_o, nco_cos_o;
    nco_122m #(
        .DITHER_EN(1)
    ) u_nco (
        .clk_61m     (clk_61m),
        .reset_n     (internal_rst_n),
        .tuning_word (active_tx_fcw),
        .sine_even   (nco_sin_e),
        .cosine_even (nco_cos_e),
        .sine_odd    (nco_sin_o),
        .cosine_odd  (nco_cos_o)
    );

    wire [7:0] dac_even, dac_odd;
    wire       rf_active;

    tx_upconverter_122m u_upconverter (
        .clk_61m      (clk_61m),
        .ce_30m       (ce_30m),
        .reset_n      (internal_rst_n),
        .tx_enable    (tx_en_reg),
        .tx_mode      (tx_mode_reg),
        .cw_key       (cw_key_reg),
        .tx_gain      (tx_gain_reg),
        .i_baseband   (cic_i),
        .q_baseband   (cic_q),
        .cos_even     (nco_cos_e),
        .sin_even     (nco_sin_e),
        .cos_odd      (nco_cos_o),
        .sin_odd      (nco_sin_o),
        .dac_even_out (dac_even),
        .dac_odd_out  (dac_odd),
        .rf_active    (rf_active)
    );

    /* Registered FPGA status word for CMD_GET_STATUS (0x03) SPI readback */
    reg active_fcw_nz_lo = 1'b0;
    reg active_fcw_nz_hi = 1'b0;
    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n) begin
            active_fcw_nz_lo <= 1'b0;
            active_fcw_nz_hi <= 1'b0;
            fpga_status_word <= 32'hA500FF00;
        end else begin
            active_fcw_nz_lo <= |active_tx_fcw[15:0];
            active_fcw_nz_hi <= |active_tx_fcw[31:16];
            fpga_status_word <= {
                8'hA5,
                spi_rx_count,
                tx_gain_reg,
                lock_stat_r,
                internal_rst_n,
                (active_fcw_nz_lo || active_fcw_nz_hi),
                rf_active,
                cw_key_reg,
                tx_mode_reg,
                tx_en_reg
            };
        end
    end

    /* Diagnostic mode 3 (TEST): drive raw 7.68 MHz 0x00/0xFF square wave directly to DAC,
       bypassing NCO/EBR/DSP blocks so DAC hardware & SB_IO can be isolated cleanly. */
    reg [2:0] raw_test_div = 3'd0;
    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n)
            raw_test_div <= 3'd0;
        else
            raw_test_div <= raw_test_div + 3'd1;
    end
    reg raw_test_active_r = 1'b0;
    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n)
            raw_test_active_r <= 1'b0;
        else
            raw_test_active_r <= tx_en_reg && (tx_mode_reg == 2'd3);
    end
    wire [7:0] dac_even_bus = raw_test_active_r ? {8{raw_test_div[2]}} : dac_even;
    wire [7:0] dac_odd_bus  = raw_test_active_r ? {8{raw_test_div[2]}} : dac_odd;

    /* MS9708 DAC interface:
       - Default: 61.44 MSPS SDR (dac_data on posedge clk_61m, dac_clk rising on negedge clk_61m).
       - DAC_DDR_122M: 122.88 MSPS DDR (dac_data even on posedge clk_61m, dac_odd_d1 on negedge clk_61m
         so even[k] & odd[k] pair cleanly with 0 LUTs on the 8.14 ns half-cycle; dac_clk rises on
         posedge clk_122m so clk_61m FF+SB_GB skew gives ~5.9 ns setup and ~2.2 ns hold). */
    genvar bit_idx;
`ifdef DAC_DDR_122M
    reg [7:0] dac_odd_d1 = 8'h80;
    always @(posedge clk_61m or negedge internal_rst_n) begin
        if (!internal_rst_n)
            dac_odd_d1 <= 8'h80;
        else
            dac_odd_d1 <= dac_odd_bus;
    end

    generate
        for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1) begin : gen_dac_ddr
            SB_IO #(
                .PIN_TYPE(6'b010000)
            ) u_dac_data_ddr (
                .PACKAGE_PIN  (dac_data[bit_idx]),
                .OUTPUT_CLK   (clk_61m),
                .CLOCK_ENABLE (1'b1),
                .OUTPUT_ENABLE(1'b1),
                .D_OUT_0      (dac_even_bus[bit_idx]),
                .D_OUT_1      (dac_odd_d1[bit_idx])
            );
        end
    endgenerate

    SB_IO #(
        .PIN_TYPE(6'b010000)
    ) dac_clock_driver (
        .PACKAGE_PIN  (dac_clk),
        .OUTPUT_CLK   (clk_122m),
        .CLOCK_ENABLE (1'b1),
        .OUTPUT_ENABLE(1'b1),
        .D_OUT_0      (1'b1),
        .D_OUT_1      (1'b0)
    );
`else
    generate
        for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1) begin : gen_dac_sdr
            SB_IO #(
                .PIN_TYPE(6'b010100)
            ) u_dac_data_sdr (
                .PACKAGE_PIN  (dac_data[bit_idx]),
                .OUTPUT_CLK   (clk_61m),
                .CLOCK_ENABLE (1'b1),
                .OUTPUT_ENABLE(1'b1),
                .D_OUT_0      (dac_even_bus[bit_idx])
            );
        end
    endgenerate

    SB_IO #(
        .PIN_TYPE(6'b010000)
    ) dac_clock_driver (
        .PACKAGE_PIN  (dac_clk),
        .OUTPUT_CLK   (clk_61m),
        .CLOCK_ENABLE (1'b1),
        .OUTPUT_ENABLE(1'b1),
        .D_OUT_0      (1'b0),
        .D_OUT_1      (1'b1)
    );
`endif

    assign led_green   = ~internal_rst_n;
    assign led_yellow  = ~spi_led_active;
    assign led_red     = ~rf_active;
    assign adc_clk     = 1'b0;
    assign i2s_rx_data = 1'b0;
    assign fpga_int    = 1'b0;

endmodule
