`timescale 1ns/1ps

`ifndef SYNTHESIS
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
    assign PACKAGE_PIN = OUTPUT_ENABLE ? (OUTPUT_CLK ? D_OUT_0 : D_OUT_1) : 1'bz;
endmodule
`endif

//=============================================================================
// Testbench: ddc_rx_top_tb
// Description: Self-checking RTL verification for standalone half-duplex DDC RX:
//   1. Drives synthetic MS9280 offset-binary RF tones (7.074 MHz +/- 1.5 kHz)
//      and verifies USB/LSB sideband recovery + rejection at 48 kHz and 96 kHz.
//   2. Verifies adc_otr interrupt latching (fpga_int) and SPI CLEAR_OTR.
//   3. Verifies TX DAC remains clamped idle (dac_data=0x80, dac_clk=0).
//=============================================================================

module ddc_rx_top_tb;
    localparam real CLK_HZ = 30720000.0;
    localparam real PI     = 3.14159265358979323846;

    reg        clk = 1'b0;
    wire       adc_clk;
    wire       dac_clk;
    reg  [7:0] adc_data = 8'h80;
    reg        adc_otr  = 1'b0;
    wire [7:0] dac_data;
    wire       spi_miso;
    reg        spi_mosi = 1'b0;
    reg        spi_sck  = 1'b0;
    reg        spi_cs   = 1'b1;
    wire       i2s_bck;
    wire       i2s_ws;
    wire       i2s_rx_data;
    wire       fpga_int;
    wire       led_red, led_yellow, led_green;

    always #16.276 clk = ~clk;

    ddc_rx_top dut (
        .clk            (clk),
        .adc_clk        (adc_clk),
        .dac_clk        (dac_clk),
        .adc_data       (adc_data),
        .adc_otr        (adc_otr),
        .dac_data       (dac_data),
        .spi_miso       (spi_miso),
        .spi_mosi       (spi_mosi),
        .spi_sck        (spi_sck),
        .spi_cs         (spi_cs),
        .i2s_bck        (i2s_bck),
        .i2s_ws         (i2s_ws),
        .i2s_rx_data    (i2s_rx_data),
        .i2s_tx_data    (1'b0),
        .fpga_int       (fpga_int),
        .encoder_a      (1'b0),
        .encoder_b      (1'b0),
        .encoder_button (1'b0),
        .pmod           (4'b0000),
        .led_red        (led_red),
        .led_yellow     (led_yellow),
        .led_green      (led_green)
    );

    real rf_test_hz = 7075500.0;
    reg [31:0] adc_tick = 32'd0;
    integer adc_val;

    always @(negedge clk) begin
        adc_tick <= adc_tick + 32'd1;
        adc_val = 128 + $rtoi(110.0 * $cos(2.0 * PI * rf_test_hz * $itor(adc_tick) / CLK_HZ));
        if (adc_val < 0) adc_val = 0;
        if (adc_val > 255) adc_val = 255;
        adc_data <= adc_val[7:0];
    end

    task automatic spi_send_byte(input [7:0] b);
        integer i;
        begin
            for (i = 7; i >= 0; i = i - 1) begin
                spi_mosi = b[i];
                #40;
                spi_sck = 1'b1;
                #40;
                spi_sck = 1'b0;
            end
        end
    endtask

    task automatic spi_send_cmd(input [7:0] cmd, input [31:0] val);
        begin
            spi_cs = 1'b0;
            #40;
            spi_send_byte(8'hD5);
            spi_send_byte(8'h01);
            spi_send_byte(cmd);
            spi_send_byte(8'h04);
            spi_send_byte(val[7:0]);
            spi_send_byte(val[15:8]);
            spi_send_byte(val[23:16]);
            spi_send_byte(val[31:24]);
            #40;
            spi_cs = 1'b1;
            #500;
        end
    endtask

    task automatic capture_rx_iq(
        input integer fs_hz,
        input real    f_bb_hz,
        input integer n_frames,
        output real   rx_usb_db,
        output real   rx_lsb_db,
        output real   rx_peak
    );
        integer frame, b, settle, n_fft;
        reg [31:0] rx_word_i, rx_word_q;
        real ang, re_usb, im_usb, re_lsb, im_lsb, mag_usb, mag_lsb;
        real sample_i_r, sample_q_r;
        begin
            settle = n_frames / 3;
            n_fft  = n_frames - settle;
            re_usb = 0.0; im_usb = 0.0;
            re_lsb = 0.0; im_lsb = 0.0;
            rx_peak = 0.0;

            @(negedge i2s_ws);
            for (frame = 0; frame < n_frames; frame = frame + 1) begin
                if (dac_data !== 8'h80 || dac_clk !== 1'b0) begin
                    $display("FAIL: TX output not idle in ddc_rx_top (dac_data=%h, dac_clk=%b)", dac_data, dac_clk);
                    $fatal(1);
                end

                rx_word_i = 32'd0;
                rx_word_q = 32'd0;
                for (b = 31; b >= 0; b = b - 1) begin
                    @(posedge i2s_bck);
                    rx_word_i[b] = i2s_rx_data;
                end
                for (b = 31; b >= 0; b = b - 1) begin
                    @(posedge i2s_bck);
                    rx_word_q[b] = i2s_rx_data;
                end

                if (frame >= settle) begin
                    sample_i_r = $itor($signed(rx_word_i[31:8])) / 8388608.0;
                    sample_q_r = $itor($signed(rx_word_q[31:8])) / 8388608.0;
                    if ($hypot(sample_i_r, sample_q_r) > rx_peak)
                        rx_peak = $hypot(sample_i_r, sample_q_r);

                    ang = 2.0 * PI * f_bb_hz * (frame - settle) / fs_hz;
                    re_usb = re_usb + (sample_i_r * $cos(ang) + sample_q_r * $sin(ang));
                    im_usb = im_usb + (sample_q_r * $cos(ang) - sample_i_r * $sin(ang));
                    re_lsb = re_lsb + (sample_i_r * $cos(ang) - sample_q_r * $sin(ang));
                    im_lsb = im_lsb + (sample_q_r * $cos(ang) + sample_i_r * $sin(ang));
                end
            end

            mag_usb = $hypot(re_usb, im_usb) / n_fft;
            mag_lsb = $hypot(re_lsb, im_lsb) / n_fft;
            rx_usb_db = 20.0 * $log10(mag_usb + 1e-12);
            rx_lsb_db = 20.0 * $log10(mag_lsb + 1e-12);
        end
    endtask

    real usb_db, lsb_db, peak_amp;
    reg [31:0] fcw_7m;

    initial begin
        #15000;
        fcw_7m = 32'd989016883; // round(7074000 * 2^32 / 30720000)

        spi_send_cmd(8'h01, fcw_7m);
        spi_send_cmd(8'h02, 32'd48000);

        rf_test_hz = 7075500.0; // +1.5 kHz USB
        capture_rx_iq(48000, 1500.0, 96, usb_db, lsb_db, peak_amp);
        $display("RX 48kHz USB (+1.5 kHz): peak=%.4f, +1.5k=%.2f dBFS, -1.5k=%.2f dBFS (supp=%.2f dB)",
                 peak_amp, usb_db, lsb_db, usb_db - lsb_db);
        if (peak_amp < 0.1 || (usb_db - lsb_db) < 45.0) begin
            $display("FAIL: 48 kHz RX USB recovery below threshold");
            $fatal(1);
        end

        rf_test_hz = 7072500.0; // -1.5 kHz LSB
        capture_rx_iq(48000, 1500.0, 96, usb_db, lsb_db, peak_amp);
        $display("RX 48kHz LSB (-1.5 kHz): peak=%.4f, -1.5k=%.2f dBFS, +1.5k=%.2f dBFS (supp=%.2f dB)",
                 peak_amp, lsb_db, usb_db, lsb_db - usb_db);
        if (peak_amp < 0.1 || (lsb_db - usb_db) < 45.0) begin
            $display("FAIL: 48 kHz RX LSB recovery below threshold");
            $fatal(1);
        end

        spi_send_cmd(8'h02, 32'd96000);
        rf_test_hz = 7077000.0; // +3.0 kHz USB @ 96 kHz
        capture_rx_iq(96000, 3000.0, 144, usb_db, lsb_db, peak_amp);
        $display("RX 96kHz USB (+3.0 kHz): peak=%.4f, +3.0k=%.2f dBFS, -3.0k=%.2f dBFS (supp=%.2f dB)",
                 peak_amp, usb_db, lsb_db, usb_db - lsb_db);
        if (peak_amp < 0.1 || (usb_db - lsb_db) < 45.0) begin
            $display("FAIL: 96 kHz RX USB recovery below threshold");
            $fatal(1);
        end

        /* OTR interrupt latch + CLEAR_OTR check */
        adc_otr = 1'b1;
        #300;
        adc_otr = 1'b0;
        #200;
        if (fpga_int !== 1'b1) begin
            $display("FAIL: fpga_int did not latch on adc_otr");
            $fatal(1);
        end
        spi_send_cmd(8'h04, 32'd1);
        #200;
        if (fpga_int !== 1'b0) begin
            $display("FAIL: fpga_int did not clear on CLEAR_OTR");
            $fatal(1);
        end

        $display("PASS: Standalone DDC RX RTL verified (48/96 kHz USB/LSB + OTR + idle DAC)");
        $finish;
    end

endmodule
