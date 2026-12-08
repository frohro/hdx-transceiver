`timescale 1ns/1ps

//=============================================================================
// Module: rx_fir_decimator
// Description: 43-Tap (22 symmetric half-taps H0..H21) 2x CIC-Compensating
//              FIR Decimator for the Half-Duplex DDC Receiver.
//              Stores the 43-tap I/Q delay lines in 4 circular SB_RAM40_4K
//              blocks (64x16 each) with a 6-bit valid sample counter, and
//              computes I and Q sequentially using one pipelined SB_MAC16.
//              DC gain: H0 + 2*sum(H1..H21) = 32768 (unity mapped 16->24 bit).
//=============================================================================

module rx_fir_decimator (
    input  wire               clk_30m,
    input  wire               reset_n,
    input  wire signed [15:0] i_in,
    input  wire signed [15:0] q_in,
    input  wire               valid_in,
    input  wire               emit_phase,
    output reg  signed [23:0] i_out,
    output reg  signed [23:0] q_out,
    output reg                valid_out
);
    /* 43-tap symmetric inverse-CIC3 FIR coefficients (H0 + 2*sum(H1..H21) = 32768) */
    localparam signed [15:0] H0  =  16'sd18216;
    localparam signed [15:0] H1  =  16'sd11007;
    localparam signed [15:0] H2  = -16'sd1170;
    localparam signed [15:0] H3  = -16'sd4376;
    localparam signed [15:0] H4  =  16'sd335;
    localparam signed [15:0] H5  =  16'sd2526;
    localparam signed [15:0] H6  = -16'sd148;
    localparam signed [15:0] H7  = -16'sd1647;
    localparam signed [15:0] H8  =  16'sd83;
    localparam signed [15:0] H9  =  16'sd1117;
    localparam signed [15:0] H10 = -16'sd46;
    localparam signed [15:0] H11 = -16'sd773;
    localparam signed [15:0] H12 =  16'sd37;
    localparam signed [15:0] H13 =  16'sd514;
    localparam signed [15:0] H14 = -16'sd11;
    localparam signed [15:0] H15 = -16'sd355;
    localparam signed [15:0] H16 =  16'sd27;
    localparam signed [15:0] H17 =  16'sd199;
    localparam signed [15:0] H18 =  16'sd11;
    localparam signed [15:0] H19 = -16'sd147;
    localparam signed [15:0] H20 =  16'sd22;
    localparam signed [15:0] H21 =  16'sd71;

    /* 4x 64x16 circular EBRs so tap_left and tap_right read in parallel (no reset on RDATA) */
    (* ram_style = "block" *) reg signed [15:0] i_ram_l [0:63];
    (* ram_style = "block" *) reg signed [15:0] i_ram_r [0:63];
    (* ram_style = "block" *) reg signed [15:0] q_ram_l [0:63];
    (* ram_style = "block" *) reg signed [15:0] q_ram_r [0:63];

    integer init_idx;
    initial begin
        for (init_idx = 0; init_idx < 64; init_idx = init_idx + 1) begin
            i_ram_l[init_idx] = 16'sd0;
            i_ram_r[init_idx] = 16'sd0;
            q_ram_l[init_idx] = 16'sd0;
            q_ram_r[init_idx] = 16'sd0;
        end
    end

    reg signed [15:0] i_l_rdata, i_r_rdata;
    reg signed [15:0] q_l_rdata, q_r_rdata;

    /* Sequential MAC FSM: I channel (k=0..21) then Q channel (k=0..21) */
    localparam [2:0] ST_IDLE    = 3'd0,
                     ST_MAC_I   = 3'd1,
                     ST_FLUSH_I = 3'd2,
                     ST_MAC_Q   = 3'd3,
                     ST_FLUSH_Q = 3'd4;

    reg [2:0] state;
    reg [4:0] tap_idx;
    reg [2:0] flush_cnt;
    reg [5:0] wr_ptr;
    reg [5:0] valid_cnt;

    reg       mac_issue, mac_first;
    reg       mac_en_d1, mac_en_d2, mac_en_d3, mac_en_d4;
    reg       mac_first_d1, mac_first_d2, mac_first_d3, mac_first_d4;
    reg       l_valid_d1, r_valid_d1, k0_d1, ch_q_d1;
    reg signed [15:0] coeff_d1;

    /* Reset-free DSP operand/product registers for clean SB_MAC16 inference */
    reg signed [15:0] pre_adder;
    reg signed [15:0] coeff_r;
    reg signed [15:0] mult_a_r;
    reg signed [15:0] mult_b_r;
    reg signed [31:0] mult_reg;
    reg signed [35:0] acc;
    reg signed [29:0] acc_rounded;
    reg signed [23:0] i_hold;

    function automatic signed [15:0] get_coeff(input [4:0] idx);
        begin
            case (idx)
                5'd0:    get_coeff = H0 >>> 1; // 9108 exact (matches >>> 1 on symmetric pair sum)
                5'd1:    get_coeff = H1;
                5'd2:    get_coeff = H2;
                5'd3:    get_coeff = H3;
                5'd4:    get_coeff = H4;
                5'd5:    get_coeff = H5;
                5'd6:    get_coeff = H6;
                5'd7:    get_coeff = H7;
                5'd8:    get_coeff = H8;
                5'd9:    get_coeff = H9;
                5'd10:   get_coeff = H10;
                5'd11:   get_coeff = H11;
                5'd12:   get_coeff = H12;
                5'd13:   get_coeff = H13;
                5'd14:   get_coeff = H14;
                5'd15:   get_coeff = H15;
                5'd16:   get_coeff = H16;
                5'd17:   get_coeff = H17;
                5'd18:   get_coeff = H18;
                5'd19:   get_coeff = H19;
                5'd20:   get_coeff = H20;
                5'd21:   get_coeff = H21;
                default: get_coeff = 16'sd0;
            endcase
        end
    endfunction

    wire [5:0] wr_ptr_next = wr_ptr + 6'd1;
    wire [5:0] age_l       = 6'd21 - {1'b0, tap_idx};
    wire [5:0] age_r       = 6'd21 + {1'b0, tap_idx};
    wire [5:0] raddr_l     = wr_ptr - age_l;
    wire [5:0] raddr_r     = wr_ptr - age_r;

    /* Stage 2: mask invalid startup samples, select I vs Q channel, symmetric pre-add */
    wire signed [15:0] tap_left  = l_valid_d1 ? (ch_q_d1 ? q_l_rdata : i_l_rdata) : 16'sd0;
    wire signed [15:0] tap_right = r_valid_d1 ? (ch_q_d1 ? q_r_rdata : i_r_rdata) : 16'sd0;
    wire signed [16:0] pair_sum  = $signed({tap_left[15], tap_left}) + $signed({tap_right[15], tap_right});
    wire signed [15:0] pair_half = k0_d1 ? tap_left : $signed(pair_sum[16:1]);

    wire signed [35:0] acc_rnd_full = (acc + 36'sd32) >>> 6;

    function automatic signed [23:0] sat_24(input signed [29:0] val);
        begin
            if ((&val[29:23]) || (~|val[29:23]))
                sat_24 = val[23:0];
            else
                sat_24 = val[29] ? -24'sd8388608 : 24'sd8388607;
        end
    endfunction

    always @(posedge clk_30m) begin
        if (valid_in) begin
            i_ram_l[wr_ptr_next] <= i_in;
            i_ram_r[wr_ptr_next] <= i_in;
            q_ram_l[wr_ptr_next] <= q_in;
            q_ram_r[wr_ptr_next] <= q_in;
        end

        i_l_rdata   <= i_ram_l[raddr_l];
        i_r_rdata   <= i_ram_r[raddr_r];
        q_l_rdata   <= q_ram_l[raddr_l];
        q_r_rdata   <= q_ram_r[raddr_r];

        pre_adder   <= pair_half;
        coeff_r     <= coeff_d1;
        mult_a_r    <= pre_adder;
        mult_b_r    <= coeff_r;
        mult_reg    <= mult_a_r * mult_b_r;

        if (mac_en_d4)
            acc <= mac_first_d4 ? {{4{mult_reg[31]}}, mult_reg}
                                : (acc + {{4{mult_reg[31]}}, mult_reg});

        acc_rounded <= acc_rnd_full[29:0];
    end

    always @(posedge clk_30m or negedge reset_n) begin
        if (!reset_n) begin
            state        <= ST_IDLE;
            tap_idx      <= 5'd0;
            flush_cnt    <= 3'd0;
            wr_ptr       <= 6'd0;
            valid_cnt    <= 6'd0;
            mac_issue    <= 1'b0;
            mac_first    <= 1'b0;
            mac_en_d1    <= 1'b0;
            mac_en_d2    <= 1'b0;
            mac_en_d3    <= 1'b0;
            mac_en_d4    <= 1'b0;
            mac_first_d1 <= 1'b0;
            mac_first_d2 <= 1'b0;
            mac_first_d3 <= 1'b0;
            mac_first_d4 <= 1'b0;
            l_valid_d1   <= 1'b0;
            r_valid_d1   <= 1'b0;
            k0_d1        <= 1'b0;
            ch_q_d1      <= 1'b0;
            coeff_d1     <= 16'sd0;
            i_hold       <= 24'sd0;
            i_out        <= 24'sd0;
            q_out        <= 24'sd0;
            valid_out    <= 1'b0;
        end else begin
            valid_out    <= 1'b0;

            l_valid_d1   <= (age_l < valid_cnt);
            r_valid_d1   <= (age_r < valid_cnt);
            k0_d1        <= (tap_idx == 5'd0);
            ch_q_d1      <= (state == ST_MAC_Q);
            coeff_d1     <= get_coeff(tap_idx);

            mac_en_d1    <= mac_issue;
            mac_en_d2    <= mac_en_d1;
            mac_en_d3    <= mac_en_d2;
            mac_en_d4    <= mac_en_d3;

            mac_first_d1 <= mac_first;
            mac_first_d2 <= mac_first_d1;
            mac_first_d3 <= mac_first_d2;
            mac_first_d4 <= mac_first_d3;

            if (valid_in) begin
                wr_ptr <= wr_ptr_next;
                if (valid_cnt < 6'd43)
                    valid_cnt <= valid_cnt + 6'd1;

                if (emit_phase) begin
                    state     <= ST_MAC_I;
                    tap_idx   <= 5'd0;
                    mac_issue <= 1'b1;
                    mac_first <= 1'b1;
                end else begin
                    mac_issue <= 1'b0;
                    mac_first <= 1'b0;
                end
            end else begin
                case (state)
                    ST_IDLE: begin
                        mac_issue <= 1'b0;
                        mac_first <= 1'b0;
                    end

                    ST_MAC_I: begin
                        mac_first <= 1'b0;
                        if (tap_idx == 5'd21) begin
                            state     <= ST_FLUSH_I;
                            flush_cnt <= 3'd0;
                            mac_issue <= 1'b0;
                        end else begin
                            tap_idx <= tap_idx + 5'd1;
                        end
                    end

                    ST_FLUSH_I: begin
                        if (flush_cnt == 3'd5) begin
                            i_hold    <= sat_24(acc_rounded);
                            state     <= ST_MAC_Q;
                            tap_idx   <= 5'd0;
                            mac_issue <= 1'b1;
                            mac_first <= 1'b1;
                        end else begin
                            flush_cnt <= flush_cnt + 3'd1;
                        end
                    end

                    ST_MAC_Q: begin
                        mac_first <= 1'b0;
                        if (tap_idx == 5'd21) begin
                            state     <= ST_FLUSH_Q;
                            flush_cnt <= 3'd0;
                            mac_issue <= 1'b0;
                        end else begin
                            tap_idx <= tap_idx + 5'd1;
                        end
                    end

                    ST_FLUSH_Q: begin
                        if (flush_cnt == 3'd5) begin
                            i_out     <= i_hold;
                            q_out     <= sat_24(acc_rounded);
                            valid_out <= 1'b1;
                            state     <= ST_IDLE;
                        end else begin
                            flush_cnt <= flush_cnt + 3'd1;
                        end
                    end

                    default: begin
                        state     <= ST_IDLE;
                        mac_issue <= 1'b0;
                        mac_first <= 1'b0;
                    end
                endcase
            end
        end
    end

endmodule
