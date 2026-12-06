module spi_cmd_parser (
    input  wire        clk_30m,
    input  wire        reset_n,
    input  wire        spi_sck,
    input  wire        spi_csn,
    input  wire        spi_mosi,
    output wire        spi_miso,
    input  wire [31:0] status_word,
    output reg         cmd_freq_valid,
    output reg [31:0]  cmd_freq_val,
    output reg         cmd_rate_valid,
    output reg [31:0]  cmd_rate_val,
    output reg         cmd_clear_otr,
    output reg         cmd_tx_ctrl_valid,
    output reg [31:0]  cmd_tx_ctrl_val,
    output reg         cmd_tx_gain_valid,
    output reg [31:0]  cmd_tx_gain_val,
    output reg         cmd_tx_freq_valid,
    output reg [31:0]  cmd_tx_freq_val,
    output wire        led_red,
    output wire        led_yellow,
    output wire        led_green
);
    localparam [7:0] SYNC_BYTE = 8'hD5;
    localparam [7:0] PROTOCOL_VERSION = 8'h01;
    localparam [7:0] PAYLOAD_LENGTH = 8'h04;
    localparam [7:0] CMD_SET_FREQUENCY = 8'h01;
    localparam [7:0] CMD_SET_SAMPLE_RATE = 8'h02;
    localparam [7:0] CMD_GET_STATUS = 8'h03;
    localparam [7:0] CMD_CLEAR_OTR = 8'h04;
    localparam [7:0] CMD_SET_TX_CTRL = 8'h05;
    localparam [7:0] CMD_SET_TX_GAIN = 8'h06;
    localparam [7:0] CMD_SET_TX_FREQUENCY = 8'h07;

    reg [7:0] spi_shift = 8'h00;
    reg [2:0] bit_count = 3'd0;
    reg [2:0] byte_count = 3'd0;
    reg frame_ok = 1'b1;
    reg frame_done = 1'b0;
    reg [7:0] spi_command = 8'h00;
    reg [31:0] spi_value = 32'h00000000;
    reg        miso_armed = 1'b0;
    reg [31:0] miso_latch = 32'h00000000;
    reg        spi_miso_r = 1'b0;
    reg [7:0] shadow_command = 8'h00;
    reg [31:0] shadow_value = 32'h00000000;
    reg spi_commit_toggle = 1'b0;

    reg commit_sync_1 = 1'b0;
    reg commit_sync_2 = 1'b0;
    reg commit_seen = 1'b0;
    reg        commit_pulse_r = 1'b0;
    reg [7:0]  shadow_cmd_r   = 8'h00;
    reg [31:0] shadow_val_r   = 32'h00000000;
    reg        en_freq_r      = 1'b0;
    reg        en_rate_r      = 1'b0;
    reg        en_clear_r     = 1'b0;
    reg        en_tx_ctrl_r   = 1'b0;
    reg        en_tx_gain_r   = 1'b0;
    reg        en_tx_freq_r   = 1'b0;
    reg [31:0] val_stage_r    = 32'h00000000;

    wire [7:0] received_byte = {spi_shift[6:0], spi_mosi};
    wire parser_reset_n = reset_n && !spi_csn;

    assign spi_miso = spi_miso_r;

    always @(posedge spi_sck or negedge parser_reset_n) begin
        if (!parser_reset_n) begin
            spi_shift <= 8'h00;
            bit_count <= 3'd0;
            byte_count <= 3'd0;
            frame_ok <= 1'b1;
            frame_done <= 1'b0;
            spi_command <= 8'h00;
            spi_value <= 32'h00000000;
            miso_armed <= 1'b0;
            miso_latch <= 32'h00000000;
        end else if (!frame_done) begin
            spi_shift <= received_byte;

            if (bit_count == 3'd7) begin
                case (byte_count)
                    3'd0: begin
                        if (received_byte != SYNC_BYTE)
                            frame_ok <= 1'b0;
                    end
                    3'd1: begin
                        if (received_byte != PROTOCOL_VERSION)
                            frame_ok <= 1'b0;
                    end
                    3'd2: begin
                        spi_command <= received_byte;
                    end
                    3'd3: begin
                        if (received_byte != PAYLOAD_LENGTH)
                            frame_ok <= 1'b0;
                        else if (frame_ok && spi_command == CMD_GET_STATUS) begin
                            miso_armed <= 1'b1;
                            miso_latch <= status_word;
                        end
                    end
                    3'd4: begin
                        spi_value[7:0] <= received_byte;
                    end
                    3'd5: begin
                        spi_value[15:8] <= received_byte;
                    end
                    3'd6: begin
                        spi_value[23:16] <= received_byte;
                    end
                    3'd7: begin
                        frame_done <= 1'b1;
                    end
                    default: begin
                        frame_ok <= 1'b0;
                        frame_done <= 1'b1;
                    end
                endcase

                bit_count <= 3'd0;
                if (byte_count != 3'd7)
                    byte_count <= byte_count + 3'd1;
            end else begin
                bit_count <= bit_count + 3'd1;
            end
        end
    end

    /* Drive spi_miso on falling spi_sck edges for clean SPI Mode 0 sampling on rising spi_sck */
    always @(negedge spi_sck or negedge parser_reset_n) begin
        if (!parser_reset_n) begin
            spi_miso_r <= 1'b0;
        end else if (miso_armed && byte_count[2]) begin
            spi_miso_r <= miso_latch[{byte_count[1:0], ~bit_count}];
        end else begin
            spi_miso_r <= 1'b0;
        end
    end

    always @(posedge spi_sck or negedge reset_n) begin
        if (!reset_n) begin
            shadow_command <= 8'h00;
            shadow_value <= 32'h00000000;
            spi_commit_toggle <= 1'b0;
        end else if (!spi_csn && !frame_done && bit_count == 3'd7 &&
                     byte_count == 3'd7 && frame_ok) begin
            shadow_command <= spi_command;
            shadow_value <= {received_byte, spi_value[23:0]};
            spi_commit_toggle <= ~spi_commit_toggle;
        end
    end

    always @(posedge clk_30m or negedge reset_n) begin
        if (!reset_n) begin
            commit_sync_1     <= 1'b0;
            commit_sync_2     <= 1'b0;
            commit_seen       <= 1'b0;
            commit_pulse_r    <= 1'b0;
            shadow_cmd_r      <= 8'h00;
            shadow_val_r      <= 32'h00000000;
            en_freq_r         <= 1'b0;
            en_rate_r         <= 1'b0;
            en_clear_r        <= 1'b0;
            en_tx_ctrl_r      <= 1'b0;
            en_tx_gain_r      <= 1'b0;
            en_tx_freq_r      <= 1'b0;
            val_stage_r       <= 32'h00000000;
            cmd_freq_valid    <= 1'b0;
            cmd_freq_val      <= 32'h00000000;
            cmd_rate_valid    <= 1'b0;
            cmd_rate_val      <= 32'h00000000;
            cmd_clear_otr     <= 1'b0;
            cmd_tx_ctrl_valid <= 1'b0;
            cmd_tx_ctrl_val   <= 32'h00000000;
            cmd_tx_gain_valid <= 1'b0;
            cmd_tx_gain_val   <= 32'h000000FF;
            cmd_tx_freq_valid <= 1'b0;
            cmd_tx_freq_val   <= 32'h00000000;
        end else begin
            commit_sync_1  <= spi_commit_toggle;
            commit_sync_2  <= commit_sync_1;
            commit_pulse_r <= 1'b0;
            if (commit_sync_2 != commit_seen) begin
                commit_seen    <= commit_sync_2;
                shadow_cmd_r   <= shadow_command;
                shadow_val_r   <= shadow_value;
                commit_pulse_r <= 1'b1;
            end

            /* Stage 1: Decode 8-bit opcode into 1-bit FF enables (drives 0-LUT CEN) */
            en_freq_r    <= commit_pulse_r && (shadow_cmd_r == CMD_SET_FREQUENCY);
            en_rate_r    <= commit_pulse_r && (shadow_cmd_r == CMD_SET_SAMPLE_RATE);
            en_clear_r   <= commit_pulse_r && (shadow_cmd_r == CMD_CLEAR_OTR) && shadow_val_r[0];
            en_tx_ctrl_r <= commit_pulse_r && (shadow_cmd_r == CMD_SET_TX_CTRL);
            en_tx_gain_r <= commit_pulse_r && (shadow_cmd_r == CMD_SET_TX_GAIN);
            en_tx_freq_r <= commit_pulse_r && (shadow_cmd_r == CMD_SET_TX_FREQUENCY);
            val_stage_r  <= shadow_val_r;

            /* Stage 2: Direct registered valid strobes and 32-bit command latches */
            cmd_freq_valid    <= en_freq_r;
            cmd_rate_valid    <= en_rate_r;
            cmd_clear_otr     <= en_clear_r;
            cmd_tx_ctrl_valid <= en_tx_ctrl_r;
            cmd_tx_gain_valid <= en_tx_gain_r;
            cmd_tx_freq_valid <= en_tx_freq_r;

            if (en_freq_r)
                cmd_freq_val <= val_stage_r;
            if (en_rate_r)
                cmd_rate_val <= val_stage_r;
            if (en_tx_ctrl_r)
                cmd_tx_ctrl_val <= val_stage_r;
            if (en_tx_gain_r)
                cmd_tx_gain_val <= val_stage_r;
            if (en_tx_freq_r)
                cmd_tx_freq_val <= val_stage_r;
        end
    end

    assign led_green = cmd_freq_val[0];
    assign led_yellow = cmd_freq_val[1];
    assign led_red = cmd_freq_val[2];
endmodule
