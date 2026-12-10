`timescale 1ns/1ps

`ifndef SYNTHESIS
module SB_GB (
    input  wire USER_SIGNAL_TO_GLOBAL_BUFFER,
    output wire GLOBAL_BUFFER_OUTPUT
);
    assign #2.0 GLOBAL_BUFFER_OUTPUT = USER_SIGNAL_TO_GLOBAL_BUFFER;
endmodule

module SB_IO #(
    parameter [5:0] PIN_TYPE = 6'b000000
) (
    output wire PACKAGE_PIN,
    input  wire OUTPUT_CLK,
    input  wire CLOCK_ENABLE,
    input  wire OUTPUT_ENABLE,
    input  wire D_OUT_0,
    input  wire D_OUT_1
);
    reg q0 = 1'b0;
    reg q1 = 1'b0;

    always @(posedge OUTPUT_CLK) begin
        if (CLOCK_ENABLE)
            q0 <= D_OUT_0;
    end
    always @(negedge OUTPUT_CLK) begin
        if (CLOCK_ENABLE)
            q1 <= D_OUT_1;
    end

    wire out_val = (PIN_TYPE[5:2] == 4'b0101) ? q0 : (OUTPUT_CLK ? q0 : q1);
    assign PACKAGE_PIN = OUTPUT_ENABLE ? out_val : 1'bz;
endmodule

module SB_PLL40_CORE #(
    parameter        FEEDBACK_PATH = "SIMPLE",
    parameter        DELAY_ADJUSTMENT_MODE_FEEDBACK = "FIXED",
    parameter        DELAY_ADJUSTMENT_MODE_RELATIVE = "FIXED",
    parameter        PLLOUT_SELECT = "GENCLK",
    parameter [1:0]  SHIFTREG_DIV_MODE = 2'b00,
    parameter [3:0]  FDA_FEEDBACK = 4'b0000,
    parameter [3:0]  FDA_RELATIVE = 4'b0000,
    parameter [3:0]  DIVR = 4'b0000,
    parameter [6:0]  DIVF = 7'b0011111,
    parameter [2:0]  DIVQ = 3'b011,
    parameter [2:0]  FILTER_RANGE = 3'b011
) (
    input  wire       REFERENCECLK,
    output wire       PLLOUTCORE,
    output wire       PLLOUTGLOBAL,
    input  wire       EXTFEEDBACK,
    input  wire [7:0] DYNAMICDELAY,
    output reg        LOCK,
    input  wire       BYPASS,
    input  wire       RESETB,
    input  wire       LATCHINPUTVALUE,
    output wire       SDO,
    input  wire       SDI,
    input  wire       SCLK
);
    localparam real OUT_MHZ = (30.72 * (DIVF + 1)) / ((DIVR + 1) * (1 << DIVQ));
    reg clk_pll = 1'b0;
    reg [2:0] ref_edges = 3'd0;

    initial begin
        LOCK = 1'b0;
    end

    /* Synthesize VCO / 2^DIVQ locked to 30.72 MHz ref */
    always #(1000.0 / (2.0 * OUT_MHZ)) clk_pll = ~clk_pll;

    always @(posedge REFERENCECLK or negedge RESETB) begin
        if (!RESETB) begin
            ref_edges <= 3'd0;
            LOCK      <= 1'b0;
        end else if (ref_edges < 3'd4) begin
            ref_edges <= ref_edges + 3'd1;
        end else begin
            LOCK <= 1'b1;
        end
    end

    assign PLLOUTCORE   = BYPASS ? REFERENCECLK : clk_pll;
    assign PLLOUTGLOBAL = PLLOUTCORE;
    assign SDO          = 1'b0;
endmodule
`endif

module ddc_tx_122m_tb;

    reg clk = 1'b0;
    always #(1000.0 / (2.0 * 30.72)) clk = ~clk;

    wire       adc_clk, dac_clk;
    wire [7:0] dac_data;
    wire       spi_miso;
    reg        spi_mosi = 1'b0, spi_sck = 1'b0, spi_cs = 1'b1;
    wire       i2s_bck, i2s_ws, i2s_rx_data, fpga_int;
    reg        i2s_tx_data = 1'b0;
    reg        encoder_a = 1'b0, encoder_b = 1'b0, encoder_button = 1'b0;
    reg  [3:0] pmod = 4'd0;
    wire       led_red, led_yellow, led_green;

    ddc_tx_122m_top dut (
        .clk            (clk),
        .adc_clk        (adc_clk),
        .dac_clk        (dac_clk),
        .dac_data       (dac_data),
        .spi_miso       (spi_miso),
        .spi_mosi       (spi_mosi),
        .spi_sck        (spi_sck),
        .spi_cs         (spi_cs),
        .i2s_bck        (i2s_bck),
        .i2s_ws         (i2s_ws),
        .i2s_rx_data    (i2s_rx_data),
        .i2s_tx_data    (i2s_tx_data),
        .fpga_int       (fpga_int),
        .encoder_a      (encoder_a),
        .encoder_b      (encoder_b),
        .encoder_button (encoder_button),
        .pmod           (pmod),
        .led_red        (led_red),
        .led_yellow     (led_yellow),
        .led_green      (led_green)
    );

    localparam integer PERIOD_SAMPLES = 16;
    reg signed [23:0] cos_lut [0:PERIOD_SAMPLES-1];
    reg signed [23:0] sin_lut [0:PERIOD_SAMPLES-1];
    integer sample_idx = 0;
    reg lsb_mode = 1'b0;

    integer tx_bit = 31;
    reg [31:0] tx_word = 32'd0;
    reg signed [23:0] qv = 24'sd0;
    reg prev_ws = 1'b1;

    always @(negedge i2s_bck) begin
        if (i2s_ws != prev_ws) begin
            prev_ws <= i2s_ws;
            if (!i2s_ws) begin
                tx_word = {cos_lut[sample_idx % PERIOD_SAMPLES], 8'h00};
            end else begin
                qv = lsb_mode ? -sin_lut[sample_idx % PERIOD_SAMPLES]
                              :  sin_lut[sample_idx % PERIOD_SAMPLES];
                tx_word = {qv, 8'h00};
                sample_idx = sample_idx + 1;
            end
            i2s_tx_data <= tx_word[31];
            tx_bit <= 30;
        end else begin
            i2s_tx_data <= tx_word[tx_bit];
            if (tx_bit != 0)
                tx_bit <= tx_bit - 1;
        end
    end

    task spi_send_cmd_read(input [7:0] cmd, input [31:0] val, output [31:0] rx_val);
        reg [63:0] frame;
        reg [63:0] rx_frame;
        integer i;
        begin
            frame = {8'hD5, 8'h01, cmd, 8'h04,
                     val[7:0], val[15:8], val[23:16], val[31:24]};
            rx_frame = 64'd0;
            spi_cs = 1'b0;
            #40;
            for (i = 63; i >= 0; i = i - 1) begin
                spi_mosi = frame[i];
                #40 spi_sck = 1'b1;
                #1  rx_frame[i] = spi_miso;
                #39 spi_sck = 1'b0;
            end
            #40 spi_cs = 1'b1;
            rx_val = {rx_frame[7:0], rx_frame[15:8], rx_frame[23:16], rx_frame[31:24]};
            #300;
        end
    endtask

    task spi_send_cmd(input [7:0] cmd, input [31:0] val);
        reg [31:0] unused_rx;
        begin
            spi_send_cmd_read(cmd, val, unused_rx);
        end
    endtask

`ifdef DAC_DDR_122M
    localparam real    DAC_FS_HZ = 122880000.0;
    localparam integer DAC_MULT  = 2;
`else
    localparam real    DAC_FS_HZ = 61440000.0;
    localparam integer DAC_MULT  = 1;
`endif

    task measure_tone_dbfs(
        input integer num_dac_clks,
        input real f1_hz,
        input real f2_hz,
        output real p1_dbfs,
        output real p2_dbfs,
        output integer dac_min_out,
        output integer dac_max_out
    );
        integer k, cur;
        real acc1_i, acc1_q, acc2_i, acc2_q;
        real t_sec, ph1, ph2, v;
        real a1, a2;
        begin
            acc1_i = 0.0; acc1_q = 0.0;
            acc2_i = 0.0; acc2_q = 0.0;
            dac_min_out = 255;
            dac_max_out = 0;
            for (k = 0; k < num_dac_clks; k = k + 1) begin
                @(posedge dac_clk);
                cur = dac_data;
                if (cur < dac_min_out) dac_min_out = cur;
                if (cur > dac_max_out) dac_max_out = cur;
                t_sec = k / DAC_FS_HZ;
                v = ($itor(cur) - 128.0);
                ph1 = 2.0 * 3.141592653589793 * f1_hz * t_sec;
                ph2 = 2.0 * 3.141592653589793 * f2_hz * t_sec;
                acc1_i = acc1_i + v * $cos(ph1);
                acc1_q = acc1_q + v * $sin(ph1);
                acc2_i = acc2_i + v * $cos(ph2);
                acc2_q = acc2_q + v * $sin(ph2);
            end
            a1 = 2.0 * $sqrt(acc1_i * acc1_i + acc1_q * acc1_q) / num_dac_clks;
            a2 = 2.0 * $sqrt(acc2_i * acc2_i + acc2_q * acc2_q) / num_dac_clks;
            p1_dbfs = 20.0 * $log10((a1 / 127.0) + 1e-12);
            p2_dbfs = 20.0 * $log10((a2 / 127.0) + 1e-12);
        end
    endtask

    real p_main, p_img, p_usb, p_lsb, supp_db;
    integer d_min, d_max;
    reg [31:0] status_read;
    integer idx;

    /* 14.050 MHz encoded in standard 30.72 MHz FCW:
       round(14050000 * 2^32 / 30720000) = 1964332373 */
    localparam [31:0] FCW_14050 = 32'd1964332373;

    initial begin
        for (idx = 0; idx < PERIOD_SAMPLES; idx = idx + 1) begin
            /* Full-scale 16-bit S16_LE audio left-aligned into 24-bit I2S: 32767 * 256 = 8388352 */
            cos_lut[idx] = $rtoi(8388352.0 * $cos(2.0 * 3.141592653589793 * idx / PERIOD_SAMPLES));
            sin_lut[idx] = $rtoi(8388352.0 * $sin(2.0 * 3.141592653589793 * idx / PERIOD_SAMPLES));
        end

        #15000;
        if (dac_data !== 8'h80) begin
            $display("FAIL: Idle DAC must be 0x80, got %h", dac_data);
            $fatal(1);
        end

        /* 1. Verify 20m TONE @ 14.050 MHz (full 0x01..0xFF DAC swing) & SPI CMD_GET_STATUS MISO readback */
        spi_send_cmd(8'h01, FCW_14050);
        spi_send_cmd(8'h06, 32'd255);
        spi_send_cmd(8'h05, 32'd5); /* tx_enable=1, tx_mode=2 (TONE) */

        #20000;
        spi_send_cmd_read(8'h03, 32'd0, status_read);
        $display("SPI CMD_GET_STATUS = 0x%08h", status_read);
        if (status_read[31:24] !== 8'hA5 || status_read[7:4] !== 4'b1111 ||
            status_read[2:0] !== 3'b101 || status_read[15:8] !== 8'd255 ||
            status_read[23:16] < 8'd3) begin
            $display("FAIL: Unexpected SPI status readback 0x%08h", status_read);
            $fatal(1);
        end

        measure_tone_dbfs(4096 * DAC_MULT, 14050000.0, 16670000.0, p_main, p_img, d_min, d_max);
        $display("%0.2fM %s TONE @ 14.050 MHz: carrier=%0.2f dBFS, span=0x%02X..0x%02X, old 16.67 MHz image=%0.2f dBFS",
                 DAC_FS_HZ / 1e6, (DAC_MULT == 2) ? "DDR" : "SDR", p_main, d_min, d_max, p_img);
        if (p_main < -0.5 || p_img > -40.0 || d_min !== 8'h01 || d_max !== 8'hFF) begin
            $display("FAIL: Expected full-range 14.050 MHz (0x01..0xFF) and suppressed 16.670 MHz");
            $fatal(1);
        end

        if (DAC_MULT == 2) begin
            measure_tone_dbfs(4096 * DAC_MULT, 14050000.0, 47390000.0, p_main, p_img, d_min, d_max);
            $display("122.88M DDR 61.44M-Nyquist image check @ 47.390 MHz: %0.2f dBFS", p_img);
            if (p_img > -40.0) begin
                $display("FAIL: Expected 47.390 MHz image suppressed in 122.88M DDR mode");
                $fatal(1);
            end
        end

        /* 2. Verify 48 kHz IQ USB (+3 kHz) & LSB (-3 kHz) modulation @ 14.050 MHz (full 0x01..0xFF swing) */
        spi_send_cmd(8'h05, 32'd1); /* tx_enable=1, tx_mode=0 (IQ) */
        #400000;
        measure_tone_dbfs(61440 * DAC_MULT, 14053000.0, 14047000.0, p_usb, p_lsb, d_min, d_max);
        supp_db = p_usb - p_lsb;
        $display("%0.2fM %s IQ 48k USB (+3 kHz @ 14.050 MHz): USB=%0.2f dBFS, span=0x%02X..0x%02X, LSB=%0.2f dBFS (supp = %0.2f dB)",
                 DAC_FS_HZ / 1e6, (DAC_MULT == 2) ? "DDR" : "SDR", p_usb, d_min, d_max, p_lsb, supp_db);
        if (p_usb < -0.5 || supp_db < 40.0 || d_min > 8'h02 || d_max < 8'hFE) begin
            $display("FAIL: Insufficient 48k USB DAC range or suppression: USB=%0.2f dBFS, span=0x%02X..0x%02X, supp=%0.2f dB",
                     p_usb, d_min, d_max, supp_db);
            $fatal(1);
        end

        lsb_mode = 1'b1;
        #400000;
        measure_tone_dbfs(61440 * DAC_MULT, 14053000.0, 14047000.0, p_usb, p_lsb, d_min, d_max);
        supp_db = p_lsb - p_usb;
        $display("%0.2fM %s IQ 48k LSB (-3 kHz @ 14.050 MHz): LSB=%0.2f dBFS, span=0x%02X..0x%02X, USB=%0.2f dBFS (supp = %0.2f dB)",
                 DAC_FS_HZ / 1e6, (DAC_MULT == 2) ? "DDR" : "SDR", p_lsb, d_min, d_max, p_usb, supp_db);
        if (p_lsb < -0.5 || supp_db < 40.0 || d_min > 8'h02 || d_max < 8'hFE) begin
            $display("FAIL: Insufficient 48k LSB DAC range or suppression: LSB=%0.2f dBFS, span=0x%02X..0x%02X, supp=%0.2f dB",
                     p_lsb, d_min, d_max, supp_db);
            $fatal(1);
        end

        /* 2b. Verify dynamic runtime 48 kHz -> 96 kHz switch (+6 kHz USB @ 14.050 MHz) */
        lsb_mode = 1'b0;
        spi_send_cmd(8'h02, 32'd96000);
        #400000;
        measure_tone_dbfs(61440 * DAC_MULT, 14056000.0, 14044000.0, p_usb, p_lsb, d_min, d_max);
        supp_db = p_usb - p_lsb;
        $display("%0.2fM %s IQ 96k USB (+6 kHz @ 14.050 MHz after 48k->96k switch): USB=%0.2f dBFS, span=0x%02X..0x%02X, LSB=%0.2f dBFS (supp = %0.2f dB)",
                 DAC_FS_HZ / 1e6, (DAC_MULT == 2) ? "DDR" : "SDR", p_usb, d_min, d_max, p_lsb, supp_db);
        if (p_usb < -0.5 || supp_db < 40.0 || d_min > 8'h02 || d_max < 8'hFE) begin
            $display("FAIL: 96k rate switch attenuated or corrupted IQ TX: USB=%0.2f dBFS, span=0x%02X..0x%02X, supp=%0.2f dB",
                     p_usb, d_min, d_max, supp_db);
            $fatal(1);
        end

        /* 2c. Verify CW key-down ramp reaches full symmetric DAC swing (0x01..0xFF) */
        spi_send_cmd(8'h05, 32'd11); /* tx_enable=1, tx_mode=1 (CW), cw_key=1 */
        #2650000;
        measure_tone_dbfs(4096 * DAC_MULT, 14050000.0, 16670000.0, p_main, p_img, d_min, d_max);
        $display("%0.2fM %s CW key-down @ 14.050 MHz: carrier=%0.2f dBFS, span=0x%02X..0x%02X",
                 DAC_FS_HZ / 1e6, (DAC_MULT == 2) ? "DDR" : "SDR", p_main, d_min, d_max);
        if (p_main < -0.5 || d_min !== 8'h01 || d_max !== 8'hFF) begin
            $display("FAIL: CW steady carrier did not reach full DAC span (0x01..0xFF)");
            $fatal(1);
        end

        /* 3. Verify raw TEST square-wave bypass (tx_mode=3 -> 0x00 / 0xFF) */
        spi_send_cmd(8'h05, 32'd7); /* tx_enable=1, tx_mode=3 (TEST) */
        begin : check_raw_test
            integer seen_lo, seen_hi, tc;
            seen_lo = 0;
            seen_hi = 0;
            for (tc = 0; tc < 32 * DAC_MULT; tc = tc + 1) begin
                @(posedge dac_clk);
                if (dac_data === 8'h00) seen_lo = seen_lo + 1;
                if (dac_data === 8'hFF) seen_hi = seen_hi + 1;
            end
            if (seen_lo < 4 || seen_hi < 4) begin
                $display("FAIL: TXMODE,TEST did not toggle 0x00/0xFF (lo=%0d hi=%0d)", seen_lo, seen_hi);
                $fatal(1);
            end
        end

        /* 4. Verify idle clamp */
        spi_send_cmd(8'h05, 32'd0);
        #1000;
        if (dac_data !== 8'h80) begin
            $display("FAIL: Disabled DAC must return to 0x80, got %h", dac_data);
            $fatal(1);
        end

        $display("PASS: %0.2f MSPS %s half-duplex TX + full-scale DAC swing + SPI status verified",
                 DAC_FS_HZ / 1e6, (DAC_MULT == 2) ? "DDR" : "SDR");
        $finish;
    end

endmodule
