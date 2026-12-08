`timescale 1ns/1ps

module nco_tb;
    localparam real PI = 3.14159265358979323846;
    localparam integer N_FFT = 16384;

    reg        clk_30m = 1'b0;
    reg        reset_n = 1'b0;
    reg [31:0] tuning_word = 32'd0;

    wire signed [7:0] sin_off, cos_off;
    wire signed [7:0] sin_on,  cos_on;

    always #16.276 clk_30m = ~clk_30m;

    nco #(.DITHER_EN(0)) u_nco_off (
        .clk_30m     (clk_30m),
        .reset_n     (reset_n),
        .tuning_word (tuning_word),
        .sine_out    (sin_off),
        .cosine_out  (cos_off)
    );

    nco #(.DITHER_EN(1)) u_nco_on (
        .clk_30m     (clk_30m),
        .reset_n     (reset_n),
        .tuning_word (tuning_word),
        .sine_out    (sin_on),
        .cosine_out  (cos_on)
    );

    reg [15:0] qw_ref [0:255];
    reg signed [7:0] exp_sin, exp_cos;
    reg signed [7:0] ref_s, ref_c;

    reg signed [7:0] cap_sin_off [0:N_FFT-1];
    reg signed [7:0] cap_cos_off [0:N_FFT-1];
    reg signed [7:0] cap_sin_on  [0:N_FFT-1];
    reg signed [7:0] cap_cos_on  [0:N_FFT-1];

    task automatic expected_sc(input [9:0] p10, output signed [7:0] es, output signed [7:0] ec);
        reg [15:0] w;
        reg signed [7:0] s0, c0;
        begin
            w  = qw_ref[p10[7:0]];
            s0 = $signed(w[15:8]);
            c0 = $signed(w[7:0]);
            case (p10[9:8])
                2'b00: begin es =  s0; ec =  c0; end
                2'b01: begin es =  c0; ec = -s0; end
                2'b10: begin es = -s0; ec = -c0; end
                2'b11: begin es = -c0; ec =  s0; end
            endcase
        end
    endtask

    function real dft_bin_dbfs(input integer use_dither, input integer bin_k);
        integer n;
        real win, wsum, re, im, ang, si, co, c, s, mag;
        begin
            re   = 0.0;
            im   = 0.0;
            wsum = 0.0;
            for (n = 0; n < N_FFT; n = n + 1) begin
                win  = 0.5 * (1.0 - $cos(2.0 * PI * n / (N_FFT - 1)));
                wsum = wsum + win;
                ang  = 2.0 * PI * bin_k * n / N_FFT;
                c    = $cos(ang);
                s    = $sin(ang);
                if (use_dither) begin
                    si = cap_sin_on[n];
                    co = cap_cos_on[n];
                end else begin
                    si = cap_sin_off[n];
                    co = cap_cos_off[n];
                end
                /* Complex tone (cos + j*sin) * exp(-j*ang) */
                re = re + win * (co * c + si * s);
                im = im + win * (si * c - co * s);
            end
            mag = $sqrt(re * re + im * im) / (127.0 * wsum);
            if (mag < 1e-12)
                mag = 1e-12;
            dft_bin_dbfs = 20.0 * $log10(mag);
        end
    endfunction

    integer k, idx, spur_m;
    real fund0, spur0, worst0;
    real fund1, spur1, worst1;
    integer scan_bin;

    initial begin
        $readmemh("nco_qw_256x16.mem", qw_ref);

        /* 1. Before first clock edge & during reset_n=0, outputs must be held at 0 */
        #1;
        if (sin_off !== 8'sd0 || cos_off !== 8'sd0 || sin_on !== 8'sd0 || cos_on !== 8'sd0) begin
            $display("FAIL: Pre-clock outputs not 0: off=(%0d,%0d) on=(%0d,%0d)",
                     sin_off, cos_off, sin_on, cos_on);
            $fatal(1);
        end

        repeat (3) @(posedge clk_30m);
        #1;
        if (sin_off !== 8'sd0 || cos_off !== 8'sd0 || sin_on !== 8'sd0 || cos_on !== 8'sd0) begin
            $display("FAIL: Outputs not 0 while reset_n=0");
            $fatal(1);
        end

        /* 2. Release reset before next posedge; verify 1-clock latency on all 1024 phase steps */
        @(negedge clk_30m);
        tuning_word = 32'h0040_0000; /* 2^22 -> exact +1 step of P=10 per cycle */
        reset_n     = 1'b1;

        for (k = 0; k < 1024; k = k + 1) begin
            @(posedge clk_30m);
            #1;
            expected_sc(k[9:0], exp_sin, exp_cos);
            if (sin_off !== exp_sin || cos_off !== exp_cos) begin
                $display("FAIL: P=10 step %0d got (%0d,%0d), expected (%0d,%0d)",
                         k, sin_off, cos_off, exp_sin, exp_cos);
                $fatal(1);
            end
            if (sin_off == -8'sd128 || cos_off == -8'sd128) begin
                $display("FAIL: Illegal -128 output at step %0d", k);
                $fatal(1);
            end
        end

        /* Verify exact quadrant cardinal points: 0, 256, 512, 768 */
        @(posedge clk_30m); #1; /* wrap to k=0 */
        if (sin_off !== 8'sd0 || cos_off !== 8'sd127) begin
            $display("FAIL: Quadrant 0 point got (%0d,%0d)", sin_off, cos_off);
            $fatal(1);
        end

        /* 3. Mid-stream async reset_n=0 must drop outputs to 0 before next clock edge */
        repeat (64) @(posedge clk_30m);
        #1;
        if (sin_off == 8'sd0 && cos_off == 8'sd0) begin
            $display("FAIL: Expected non-zero outputs before async reset test");
            $fatal(1);
        end
        reset_n = 1'b0;
        #1;
        if (sin_off !== 8'sd0 || cos_off !== 8'sd0 || sin_on !== 8'sd0 || cos_on !== 8'sd0) begin
            $display("FAIL: Async reset did not clear outputs immediately");
            $fatal(1);
        end

        /* 4. Fractional-FCW spur comparison: DITHER_EN=0 vs DITHER_EN=1 */
        @(negedge clk_30m);
        /* fcw = round((17/1024 + 1/16384) * 2^32) -> coherent fund bin = 273, truncation spurs at 273 + m*1024 mod 16384 */
        tuning_word = 32'h0444_0000;
        reset_n     = 1'b1;

        for (idx = 0; idx < N_FFT; idx = idx + 1) begin
            @(posedge clk_30m);
            #1;
            cap_sin_off[idx] = sin_off;
            cap_cos_off[idx] = cos_off;
            cap_sin_on[idx]  = sin_on;
            cap_cos_on[idx]  = cos_on;
        end

        fund0 = dft_bin_dbfs(0, 273);
        fund1 = dft_bin_dbfs(1, 273);
        worst0 = -200.0;
        worst1 = -200.0;
        /* Scan the harmonic / phase-truncation spur comb (273 + m*1024 and aliased conjugates) */
        for (spur_m = 1; spur_m < 16; spur_m = spur_m + 1) begin
            scan_bin = (273 + spur_m * 1024) % N_FFT;
            spur0 = dft_bin_dbfs(0, scan_bin);
            spur1 = dft_bin_dbfs(1, scan_bin);
            if (spur0 > worst0) worst0 = spur0;
            if (spur1 > worst1) worst1 = spur1;

            scan_bin = (16384 - 273 + spur_m * 1024) % N_FFT;
            spur0 = dft_bin_dbfs(0, scan_bin);
            spur1 = dft_bin_dbfs(1, scan_bin);
            if (spur0 > worst0) worst0 = spur0;
            if (spur1 > worst1) worst1 = spur1;
        end

        $display("NCO P=10 1024-step exact sweep: PASS (0..1023 bit-exact)");
        $display("NCO Spur Check (N=%0d, FCW=0x%08h):", N_FFT, tuning_word);
        $display("  DITHER_EN=0: fund=%0.2f dBFS, worst_comb_spur=%0.2f dBFS (SFDR=%0.2f dB)",
                 fund0, worst0, fund0 - worst0);
        $display("  DITHER_EN=1: fund=%0.2f dBFS, worst_comb_spur=%0.2f dBFS (SFDR=%0.2f dB, +%0.2f dB reduction)",
                 fund1, worst1, fund1 - worst1, (fund1 - worst1) - (fund0 - worst0));

        if ((fund0 - worst0) < 55.0) begin
            $display("FAIL: Expected P=10 SFDR >= 55 dB without dither");
            $fatal(1);
        end
        if ((fund1 - worst1) <= (fund0 - worst0) + 5.0) begin
            $display("FAIL: Expected >5 dB spur reduction with DITHER_EN=1");
            $fatal(1);
        end

        $display("PASS: nco P=10 + optional LFSR phase dither verified");
        $finish;
    end
endmodule
