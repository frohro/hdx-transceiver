`timescale 1ns/1ps

module tx_cic_tb;

    reg clk_61m = 1'b0;
    always #(1000.0 / (2.0 * 61.44)) clk_61m = ~clk_61m;

    reg ce_30m = 1'b0;
    reg reset_n = 1'b0;
    always @(posedge clk_61m or negedge reset_n) begin
        if (!reset_n)
            ce_30m <= 1'b0;
        else
            ce_30m <= ~ce_30m;
    end

    reg                rate_select = 1'b0;
    reg  signed [15:0] cic_in      = 16'sd0;
    reg                cic_valid   = 1'b0;
    wire signed [15:0] cic_out;

    tx_cic_interp_61m dut_cic (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (reset_n),
        .rate_select (rate_select),
        .data_in     (cic_in),
        .valid_in    (cic_valid),
        .data_out    (cic_out)
    );

    /* Full FIR -> CIC baseband chain to verify combined gain and rate switching */
    reg                chain_rate = 1'b0;
    reg  signed [23:0] fir_in_i   = 24'sd0;
    reg  signed [23:0] fir_in_q   = 24'sd0;
    reg                fir_valid  = 1'b0;
    wire signed [15:0] fir_out_i, fir_out_q;
    wire               fir_out_valid;
    wire signed [15:0] chain_cic_i, chain_cic_q;

    tx_fir_interp_61m dut_fir (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (reset_n),
        .rate_select (chain_rate),
        .i_in        (fir_in_i),
        .q_in        (fir_in_q),
        .valid_in    (fir_valid),
        .i_out       (fir_out_i),
        .q_out       (fir_out_q),
        .valid_out   (fir_out_valid)
    );

    tx_cic_interp_61m dut_chain_cic_i (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (reset_n),
        .rate_select (chain_rate),
        .data_in     (fir_out_i),
        .valid_in    (fir_out_valid),
        .data_out    (chain_cic_i)
    );

    tx_cic_interp_61m dut_chain_cic_q (
        .clk_61m     (clk_61m),
        .ce_30m      (ce_30m),
        .reset_n     (reset_n),
        .rate_select (chain_rate),
        .data_in     (fir_out_q),
        .valid_in    (fir_out_valid),
        .data_out    (chain_cic_q)
    );

    /* Drive 1 sample into standalone CIC with 2-cycle valid_in (matching tx_fir_interp_61m)
       and track min/max output over the symbol period. */
    task send_cic_sample(
        input signed [15:0] val,
        input integer       r_ce,
        output integer      sym_min,
        output integer      sym_max
    );
        integer k, cur;
        begin
            sym_min =  32767;
            sym_max = -32768;
            if (!ce_30m)
                @(posedge clk_61m);
            cic_in    <= val;
            cic_valid <= 1'b1;
            @(posedge clk_61m); // ce_30m == 1 consumes valid_in on this edge -> ce_30m == 0
            @(posedge clk_61m); // ce_30m == 1 next
            cic_valid <= 1'b0;
            for (k = 2; k < r_ce * 2; k = k + 1) begin
                @(posedge clk_61m);
                if (cic_out === 16'sdX) begin
                    $display("FAIL: cic_out became X!");
                    $fatal(1);
                end
                cur = cic_out;
                if (cur < sym_min) sym_min = cur;
                if (cur > sym_max) sym_max = cur;
            end
        end
    endtask

    task apply_clean_reset(input reg sel_96k);
        begin
            reset_n     = 1'b0;
            rate_select = sel_96k;
            chain_rate  = sel_96k;
            cic_in      = 16'sd0;
            cic_valid   = 1'b0;
            fir_in_i    = 24'sd0;
            fir_in_q    = 24'sd0;
            fir_valid   = 1'b0;
            repeat (8) @(posedge clk_61m);
            if (cic_out !== 16'sd0 || chain_cic_i !== 16'sd0 || chain_cic_q !== 16'sd0) begin
                $display("FAIL: CIC output not 0 in reset (cic=%0d chain=%0d/%0d)",
                         cic_out, chain_cic_i, chain_cic_q);
                $fatal(1);
            end
            reset_n = 1'b1;
            repeat (6) @(posedge clk_61m);
        end
    endtask

    task test_impulse(input reg sel_96k);
        integer r_ce, n, smin, smax, peak_val;
        begin
            apply_clean_reset(sel_96k);
            r_ce = sel_96k ? 160 : 320;
            peak_val = 0;
            for (n = 0; n < 8; n = n + 1) begin
                send_cic_sample((n == 0) ? 16'sd8192 : 16'sd0, r_ce, smin, smax);
                if (smax > peak_val)
                    peak_val = smax;
            end
            $display("CIC impulse (rate_96=%0d, R=%0d, in=8192): peak=%0d tail=%0d",
                     sel_96k, r_ce, peak_val, cic_out);
            if (peak_val < 5000 || peak_val > 7000 || cic_out !== 16'sd0) begin
                $display("FAIL: CIC impulse response abnormal (peak=%0d, tail=%0d)", peak_val, cic_out);
                $fatal(1);
            end
        end
    endtask

    task test_dc_step(
        input reg           sel_96k,
        input signed [15:0] amp,
        input integer       expected_min,
        input integer       expected_max
    );
        integer r_ce, n, smin, smax, steady_val;
        begin
            /* Directly assert reset_n after any previous non-zero test (no zero-flush workaround) */
            apply_clean_reset(sel_96k);
            r_ce = sel_96k ? 160 : 320;
            for (n = 0; n < 12; n = n + 1)
                send_cic_sample(amp, r_ce, smin, smax);
            steady_val = cic_out;
            $display("CIC DC step (rate_96=%0d, R=%0d, in=%0d): steady_out=%0d (expected %0d..%0d)",
                     sel_96k, r_ce, amp, steady_val, expected_min, expected_max);
            if (steady_val < expected_min || steady_val > expected_max) begin
                $display("FAIL: CIC DC gain wrong! got %0d, expected %0d..%0d",
                         steady_val, expected_min, expected_max);
                $fatal(1);
            end
        end
    endtask

    task test_ac_sine(
        input reg  sel_96k,
        input real amp,
        input real freq_hz,
        input reg  skip_reset
    );
        integer r_ce, fs_2x, n, total_sym;
        integer smin, smax, max_out, min_out;
        integer exp_min_peak, exp_max_peak;
        real ph;
        reg signed [15:0] s_in;
        begin
            if (!skip_reset)
                apply_clean_reset(sel_96k);
            else begin
                rate_select = sel_96k;
                chain_rate  = sel_96k;
            end

            r_ce = sel_96k ? 160 : 320;
            fs_2x = sel_96k ? 192000 : 96000;
            total_sym = sel_96k ? 192 : 96; // 1.0 ms (3 full cycles @ 3 kHz)
            max_out = -32768;
            min_out =  32767;

            for (n = 0; n < total_sym; n = n + 1) begin
                ph = 2.0 * 3.141592653589793 * freq_hz * n / fs_2x;
                s_in = $rtoi(amp * $sin(ph));
                send_cic_sample(s_in, r_ce, smin, smax);
                if (n >= total_sym / 3) begin
                    if (smax > max_out) max_out = smax;
                    if (smin < min_out) min_out = smin;
                end
            end
            exp_min_peak = $rtoi(amp * 0.85);
            exp_max_peak = $rtoi(amp * 1.02);
            if (exp_max_peak > 32767) exp_max_peak = 32767;
            $display("CIC AC sine (rate_96=%0d, fin=%0.0f Hz, in_amp=%0.0f): [%0d..%0d]",
                     sel_96k, freq_hz, amp, min_out, max_out);
            if (max_out < exp_min_peak || min_out > -exp_min_peak ||
                max_out > exp_max_peak || min_out < -exp_max_peak) begin
                $display("FAIL: CIC AC amplitude out of range! got [%0d..%0d], expected +- [%0d..%0d]",
                         min_out, max_out, exp_min_peak, exp_max_peak);
                $fatal(1);
            end
        end
    endtask

    task test_fir_cic_chain(
        input reg  sel_96k,
        input real amp24,
        input real freq_hz
    );
        integer fs_in, clk_per_sym, n, k, total_sym;
        integer max_i, min_i, max_q, min_q, ci, cq;
        integer exp_min_peak, exp_max_peak;
        real ph;
        begin
            apply_clean_reset(sel_96k);

            fs_in = sel_96k ? 96000 : 48000;
            clk_per_sym = sel_96k ? 640 : 1280;
            total_sym = sel_96k ? 192 : 96; // 2.0 ms
            max_i = -32768; min_i = 32767;
            max_q = -32768; min_q = 32767;

            while (!ce_30m) @(posedge clk_61m);
            for (n = 0; n < total_sym; n = n + 1) begin
                ph = 2.0 * 3.141592653589793 * freq_hz * n / fs_in;
                fir_in_i  <= $rtoi(amp24 * $cos(ph));
                fir_in_q  <= $rtoi(amp24 * $sin(ph));
                fir_valid <= 1'b1;
                @(posedge clk_61m);
                @(posedge clk_61m);
                fir_valid <= 1'b0;
                for (k = 2; k < clk_per_sym; k = k + 1) begin
                    @(posedge clk_61m);
                    if (n >= total_sym / 3) begin
                        ci = chain_cic_i;
                        cq = chain_cic_q;
                        if (ci > max_i) max_i = ci;
                        if (ci < min_i) min_i = ci;
                        if (cq > max_q) max_q = cq;
                        if (cq < min_q) min_q = cq;
                    end
                end
            end
            exp_min_peak = $rtoi((amp24 / 256.0) * 0.90);
            exp_max_peak = $rtoi((amp24 / 256.0) * 1.02);
            $display("FIR->CIC chain (rate_96=%0d, f=%0.0f Hz, in24=%0.0f): I=[%0d..%0d] Q=[%0d..%0d]",
                     sel_96k, freq_hz, amp24, min_i, max_i, min_q, max_q);
            if (max_i < exp_min_peak || min_i > -exp_min_peak ||
                max_q < exp_min_peak || min_q > -exp_min_peak ||
                max_i > exp_max_peak || min_i < -exp_max_peak ||
                max_q > exp_max_peak || min_q < -exp_max_peak) begin
                $display("FAIL: FIR->CIC chain gain out of range! I=[%0d..%0d] Q=[%0d..%0d] (exp +- %0d..%0d)",
                         min_i, max_i, min_q, max_q, exp_min_peak, exp_max_peak);
                $fatal(1);
            end
        end
    endtask

    initial begin
        /* 1. Impulse response (48k R=320 & 96k R=160) */
        test_impulse(1'b0);
        test_impulse(1'b1);

        /* 2. DC step gain (125/128 = 0.9765625) with direct reset recovery between full-scale steps */
        test_dc_step(1'b0,  16'sd10000,   9740,   9790);
        test_dc_step(1'b0, -16'sd10000,  -9790,  -9740);
        test_dc_step(1'b0,  16'sd32767,  31950,  32050);
        test_dc_step(1'b0, -16'sd32767, -32050, -31950);

        test_dc_step(1'b1,  16'sd10000,   9740,   9790);
        test_dc_step(1'b1, -16'sd10000,  -9790,  -9740);
        test_dc_step(1'b1,  16'sd32767,  31950,  32050);
        test_dc_step(1'b1, -16'sd32767, -32050, -31950);

        /* 3. AC sine amplitude preservation & runtime 48k -> 96k -> 48k reset switching */
        test_ac_sine(1'b0, 26000.0, 3000.0, 1'b0);
        test_ac_sine(1'b1, 26000.0, 3000.0, 1'b0);
        test_ac_sine(1'b0, 26000.0, 3000.0, 1'b0);

        /* 4. Combined FIR -> CIC chain passband flatness at 48k (1.5/15 kHz) and 96k (1.5/30 kHz) */
        test_fir_cic_chain(1'b0, 6656000.0,  1500.0);
        test_fir_cic_chain(1'b0, 6656000.0, 15000.0);
        test_fir_cic_chain(1'b1, 6656000.0,  1500.0);
        test_fir_cic_chain(1'b1, 6656000.0, 30000.0);

        $display("PASS: tx_cic_interp_61m and tx_fir_interp_61m -> CIC verified at 48k/96k!");
        $finish;
    end

endmodule
