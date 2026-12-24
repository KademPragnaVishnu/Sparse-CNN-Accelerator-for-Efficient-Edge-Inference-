`timescale 1ns / 1ps
// =============================================================================
// sparse_accelerator_tb.v  -  COMPREHENSIVE METRICS TESTBENCH
//
// Extracts ALL performance metrics needed for project report:
//
//  FROM SIMULATION (no synthesis needed):
//  ???????????????????????????????????????????????????????????????
//  ?  1. Cycle Count (Latency)                                   ?
//  ?  2. Effective MACs (actual multiply-accumulates done)       ?
//  ?  3. Skipped / Gated operations (zero-weight cycles saved)   ?
//  ?  4. CPI (Cycles Per Instruction = cycles / output windows)  ?
//  ?  5. Throughput (MACs per cycle)                             ?
//  ?  6. Latency in nanoseconds (cycles x clock period)          ?
//  ?  7. MAC efficiency % (effective / total possible)           ?
//  ?  8. Cycle reduction % (dense cycles - sparse cycles)        ?
//  ?  9. Speedup ratio (dense_cycles / sparse_cycles)            ?
//  ? 10. Simulation wall-clock time ($realtime)                  ?
//  ???????????????????????????????????????????????????????????????
//
//  FROM SYNTHESIS (Run Synthesis -> Report Power in Vivado):
//  ???????????????????????????????????????????????????????????????
//  ? 11. LUT utilization                                         ?
//  ? 12. FF (Flip-Flop) utilization                              ?
//  ? 13. DSP utilization                                         ?
//  ? 14. Dynamic power (mW) - from Report Power                  ?
//  ? 15. Static power (mW)  - from Report Power                  ?
//  ???????????????????????????????????????????????????????????????
//
// NOTE: All metrics 1-10 are printed to TCL console.
//       Metrics 11-15 need Vivado Report Power (see instructions below).
//
// HOW TO GET POWER METRICS WITHOUT IMPLEMENTATION:
//   After Run Synthesis succeeds:
//   1. Open Synthesized Design
//   2. Reports menu -> Report Power
//   3. In Power Report dialog: set Activity to "Simulation"
//      and load the .saif file, OR use default vectorless analysis
//   4. Click OK - Vivado estimates power from synthesized netlist
//   This gives you dynamic + static power WITHOUT needing implementation!
// =============================================================================

module sparse_accelerator_tb;

    // =========================================================================
    // Parameters - match your sparse_accelerator module
    // =========================================================================
    parameter N       = 16;    // data bit-width
    parameter Q       = 12;    // fractional bits
    parameter n       = 6;     // input feature map side (6x6)
    parameter k       = 3;     // kernel size (3x3)
    parameter p       = 2;     // pool window (2x2)
    parameter s       = 1;     // stride
    parameter M       = 4;     // PEs per PU
    parameter NUM_PU  = 1;

    // Derived - used for metric calculations
    parameter CLK_PERIOD_NS = 10;  // 100 MHz = 10ns period
    parameter NUM_WINDOWS   = (n-k+1)*(n-k+1);  // 16 output windows
    parameter TOTAL_OPS_DENSE = k*k * NUM_WINDOWS; // 9*16 = 144

    // =========================================================================
    // DUT port declarations
    // =========================================================================
    reg          clk;
    reg          rst;
    reg          en;
    reg  [N-1:0] activation_in;
    reg  [(k*k*N)-1:0]  weight_flat;
    reg  [(k*k*4)-1:0]  index_flat;
    reg  [(k*4)-1:0]    r_pointer;
    reg  [15:0]         offset;
    reg          sparsity_mode;
    reg  [1:0]   pool_type;

    wire [N-1:0] data_out;
    wire         valid_out;
    wire         done;
    wire [31:0]  total_mac_ops;
    wire [31:0]  total_gate_ops;
    wire [31:0]  cycle_count;

    // =========================================================================
    // UUT instantiation
    // =========================================================================
    sparse_accelerator #(
        .N(N), .Q(Q), .n(n), .k(k), .p(p), .s(s), .M(M), .NUM_PU(NUM_PU)
    ) uut (
        .clk           (clk),
        .rst           (rst),
        .en            (en),
        .activation_in (activation_in),
        .weight_flat   (weight_flat),
        .index_flat    (index_flat),
        .r_pointer     (r_pointer),
        .offset        (offset),
        .sparsity_mode (sparsity_mode),
        .pool_type     (pool_type),
        .data_out      (data_out),
        .valid_out     (valid_out),
        .done          (done),
        .total_mac_ops (total_mac_ops),
        .total_gate_ops(total_gate_ops),
        .cycle_count   (cycle_count)
    );

    // =========================================================================
    // Clock: 100 MHz
    // =========================================================================
    initial clk = 0;
    always #5 clk = ~clk;

    // =========================================================================
    // Test arrays and metrics storage
    // =========================================================================
    reg [N-1:0] test_act  [0:(n*n)-1];
    reg [N-1:0] test_wgts [0:(k*k)-1];
    integer i;

    // Stored run metrics (dense and sparse)
    reg [31:0] d_mac,   s_mac;
    reg [31:0] d_gated, s_gated;
    reg [31:0] d_cyc,   s_cyc;
    real       d_start_time, s_start_time;
    real       d_end_time,   s_end_time;

    // TB-level cycle counter (independent of DUT)
    reg [31:0] tb_cycle_cnt;
    always @(posedge clk) begin
        if (rst)
            tb_cycle_cnt <= 0;
        else if (en && !done)
            tb_cycle_cnt <= tb_cycle_cnt + 1;
    end

    // =========================================================================
    // LFSR pseudo-random number generator
    // =========================================================================
    reg [31:0] rand_val;
    function [31:0] pseudo_random;
        input [31:0] seed;
        reg [31:0] tmp;
        begin
            tmp = seed;
            tmp = {tmp[30:0], tmp[31]^tmp[21]^tmp[1]^tmp[0]};
            pseudo_random = tmp;
        end
    endfunction

    // =========================================================================
    // build_csr: extract CSR index array from full weight array
    // =========================================================================
    task build_csr;
        integer j, last_nz, step;
        begin
            last_nz = -1;
            for (j = 0; j < k*k; j = j + 1) begin
                if ($signed(test_wgts[j]) != 0) begin
                    step = (last_nz == -1) ? j : (j - last_nz - 1);
                    index_flat[j*4 +: 4] = (step > 15) ? 4'd15 : step[3:0];
                    last_nz = j;
                end else begin
                    index_flat[j*4 +: 4] = 4'd0;
                end
            end
            // r_pointer per row
            begin : rp
                integer row, col, cnt;
                for (row = 0; row < k; row = row + 1) begin
                    cnt = 0;
                    for (col = 0; col < k; col = col + 1)
                        if ($signed(test_wgts[row*k+col]) != 0) cnt = cnt+1;
                    r_pointer[row*4 +: 4] = cnt[3:0];
                end
            end
            // offset = total nonzeros
            begin : off
                integer jj, tot;
                tot = 0;
                for (jj = 0; jj < k*k; jj = jj+1)
                    if ($signed(test_wgts[jj]) != 0) tot = tot+1;
                offset = tot[15:0];
            end
        end
    endtask

    // =========================================================================
    // initialize_vectors: controlled sparsity test data
    //   Weights: positions 0,2,4,6,8 = zero -> 5/9 = 56% weight sparsity
    //   Activations: every 4th = zero -> 25% activation sparsity
    // =========================================================================
    task initialize_vectors;
        input [31:0] seed;
        integer j;
        begin
            for (j = 0; j < n*n; j = j + 1) begin
                if (j % 4 == 0) begin
                    test_act[j] = 16'h0000;
                end else begin
                    rand_val    = pseudo_random(seed + j);
                    test_act[j] = rand_val[N-1:0];
                end
            end
            for (j = 0; j < k*k; j = j + 1) begin
                if (j % 2 == 0) begin
                    test_wgts[j] = 16'h0000;
                end else begin
                    rand_val     = pseudo_random(seed + n*n + j);
                    test_wgts[j] = rand_val[N-1:0];
                end
            end
            for (j = 0; j < k*k; j = j + 1)
                weight_flat[j*N +: N] = test_wgts[j];
            build_csr;
        end
    endtask

    // =========================================================================
    // print_metrics: compute and display ALL metrics for a single run
    // =========================================================================
    task print_metrics;
        input [31:0] mac_ops;
        input [31:0] gate_ops;
        input [31:0] cyc;
        input [31:0] tb_cyc;
        input        sp_mode;
        input real   elapsed_ns;
        real cpi, throughput, mac_eff, latency_ns;
        begin
            // CPI = cycles per output window
            cpi = (NUM_WINDOWS > 0) ?
                  (1.0 * cyc / NUM_WINDOWS) : 0.0;

            // Throughput = effective MACs per cycle
            throughput = (cyc > 0) ?
                         (1.0 * mac_ops / cyc) : 0.0;

            // MAC efficiency = actual MACs / maximum possible MACs
            mac_eff = (TOTAL_OPS_DENSE > 0) ?
                      (100.0 * mac_ops / TOTAL_OPS_DENSE) : 0.0;

            // Latency in nanoseconds
            latency_ns = 1.0 * cyc * CLK_PERIOD_NS;

            $display("  ???????????????????????????????????????????????????");
            $display("  ?  Mode          : %s",
                     sp_mode ? "SPARSE (sparsewise dataflow)    "
                              : "DENSE  (all MACs executed)      ");
            $display("  ???????????????????????????????????????????????????");
            $display("  ?  [LATENCY]                                      ?");
            $display("  ?    Cycle Count        : %6d cycles           ?", cyc);
            $display("  ?    TB Cycle Count     : %6d cycles           ?", tb_cyc);
            $display("  ?    Latency (ns)       : %6d ns               ?",
                     cyc * CLK_PERIOD_NS);
            $display("  ?    Simulation time    : %0.1f ns            ?", elapsed_ns);
            $display("  ???????????????????????????????????????????????????");
            $display("  ?  [OPERATIONS]                                   ?");
            $display("  ?    Effective MACs     : %6d ops             ?", mac_ops);
            $display("  ?    Gated/Skipped ops  : %6d ops             ?", gate_ops);
            $display("  ?    Total possible     : %6d ops             ?",
                     TOTAL_OPS_DENSE);
            $display("  ?    MAC efficiency     : %5.1f%%               ?", mac_eff);
            $display("  ???????????????????????????????????????????????????");
            $display("  ?  [THROUGHPUT & CPI]                             ?");
            $display("  ?    CPI (cycles/window): %5.2f cycles/window   ?", cpi);
            $display("  ?    Throughput         : %5.3f MACs/cycle      ?",
                     throughput);
            $display("  ?    Output windows     : %6d windows         ?",
                     NUM_WINDOWS);
            $display("  ???????????????????????????????????????????????????");
        end
    endtask

    // =========================================================================
    // run_pass: execute one full test, capture all metrics
    // =========================================================================
    task run_pass;
        input         sp_mode;
        input [31:0]  seed;
        input [1:0]   p_type;
        output [31:0] out_mac;
        output [31:0] out_gated;
        output [31:0] out_cyc;
        output [31:0] out_tb_cyc;
        output real   out_elapsed;
        integer       j, timeout;
        real          t_start;
        begin
            initialize_vectors(seed);
            sparsity_mode = sp_mode;
            pool_type     = p_type;

            // Reset
            en  = 0;
            rst = 1;
            #25;
            rst = 0;
            #15;

            t_start = $realtime;
            en = 1;

            // Feed activations
            for (j = 0; j < n*n; j = j + 1) begin
                @(posedge clk);
                activation_in = test_act[j];
            end

            // Wait for done (5000 clock timeout)
            timeout = 0;
            while (!done && timeout < 5000) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            if (!done) $display("  *** TIMEOUT ***");

            out_mac     = total_mac_ops;
            out_gated   = total_gate_ops;
            out_cyc     = cycle_count;
            out_tb_cyc  = tb_cycle_cnt;
            out_elapsed = $realtime - t_start;

            @(posedge clk);
            en = 0;
            #30;
        end
    endtask

    // =========================================================================
    // Additional stored metrics for comparison table
    // =========================================================================
    reg [31:0] d_tb_cyc, s_tb_cyc;
    real       d_elapsed, s_elapsed;

    // =========================================================================
    // MAIN TEST SEQUENCE
    // =========================================================================
    initial begin
        rst           = 1;
        en            = 0;
        activation_in = 0;
        weight_flat   = 0;
        index_flat    = 0;
        r_pointer     = 0;
        offset        = 0;
        sparsity_mode = 0;
        pool_type     = 0;
        #20;

        // Count nonzero weights for display
        begin : wt_count
            integer wz, wnz;
            wz = 0; wnz = 0;
            // For j%2==0 pattern: positions 0,2,4,6,8 = zero = 5 zeros
            // positions 1,3,5,7 = nonzero = 4 nonzero
            wnz = 4; wz = 5;
            $display("????????????????????????????????????????????????????????????");
            $display("?  Project 1: Paper-Based Sparse CNN Accelerator           ?");
            $display("?  Ref: Zhu et al. IEEE TVLSI 2020                         ?");
            $display("?  Board: ZedBoard xc7z020clg484-1  |  100 MHz clock       ?");
            $display("????????????????????????????????????????????????????????????");
            $display("?  Configuration:                                          ?");
            $display("?    Input feature map : %0dx%0d = %0d activations              ?",
                     n, n, n*n);
            $display("?    Kernel size       : %0dx%0d = %0d weights                 ?",
                     k, k, k*k);
            $display("?    Nonzero weights   : %0d / %0d (weight sparsity %0d%%)      ?",
                     wnz, k*k, 100*wz/(k*k));
            $display("?    Output windows    : %0dx%0d = %0d                         ?",
                     n-k+1, n-k+1, NUM_WINDOWS);
            $display("?    Pool window       : %0dx%0d                              ?",
                     p, p);
            $display("?    PEs per PU        : %0d                                 ?", M);
            $display("?    Clock period      : %0d ns                             ?",
                     CLK_PERIOD_NS);
            $display("????????????????????????????????????????????????????????????\n");
        end

        // ==============================================================
        // TEST 1: DENSE MODE
        // ==============================================================
        $display("??????????????????????????????????????????????????????????");
        $display("  TEST 1: DENSE MODE  (sparse_en=0, seed=12345, max pool)");
        $display("??????????????????????????????????????????????????????????");
        run_pass(1'b0, 32'd12345, 2'b00,
                 d_mac, d_gated, d_cyc, d_tb_cyc, d_elapsed);
        print_metrics(d_mac, d_gated, d_cyc, d_tb_cyc, 1'b0, d_elapsed);
        $display("");

        // ==============================================================
        // TEST 2: SPARSE MODE (identical input data)
        // ==============================================================
        $display("??????????????????????????????????????????????????????????");
        $display("  TEST 2: SPARSE MODE (sparse_en=1, seed=12345, max pool)");
        $display("??????????????????????????????????????????????????????????");
        run_pass(1'b1, 32'd12345, 2'b00,
                 s_mac, s_gated, s_cyc, s_tb_cyc, s_elapsed);
        print_metrics(s_mac, s_gated, s_cyc, s_tb_cyc, 1'b1, s_elapsed);
        $display("");

        // ==============================================================
        // COMPARISON TABLE
        // ==============================================================
        $display("????????????????????????????????????????????????????????????????");
        $display("?         DENSE vs SPARSE PERFORMANCE COMPARISON               ?");
        $display("????????????????????????????????????????????????????????????????");
        $display("?  Metric                    Dense        Sparse    Saving     ?");
        $display("?  ??????????????????????????????????????????????????????????  ?");
        $display("?  Effective MACs        %8d     %8d   %5d%%    ?",
                 d_mac, s_mac,
                 (d_mac>0) ? 100*(d_mac-s_mac)/d_mac : 0);
        $display("?  Gated/Skipped ops     %8d     %8d             ?",
                 d_gated, s_gated);
        $display("?  Cycle Count           %8d     %8d   %5d%%    ?",
                 d_cyc, s_cyc,
                 (d_cyc>0) ? 100*(d_cyc-s_cyc)/d_cyc : 0);
        $display("?  Latency (ns)          %8d     %8d   %5d%%    ?",
                 d_cyc*CLK_PERIOD_NS, s_cyc*CLK_PERIOD_NS,
                 (d_cyc>0) ? 100*(d_cyc-s_cyc)/d_cyc : 0);
        $display("?  CPI (cyc/window)      %8.2f     %8.2f            ?",
                 1.0*d_cyc/NUM_WINDOWS, 1.0*s_cyc/NUM_WINDOWS);
        $display("?  Throughput (MAC/cyc)  %8.3f     %8.3f            ?",
                 (d_cyc>0) ? 1.0*d_mac/d_cyc : 0.0,
                 (s_cyc>0) ? 1.0*s_mac/s_cyc : 0.0);
        $display("?  MAC efficiency        %7.1f%%     %7.1f%%            ?",
                 100.0*d_mac/TOTAL_OPS_DENSE,
                 100.0*s_mac/TOTAL_OPS_DENSE);
        $display("????????????????????????????????????????????????????????????????");
        if (s_cyc < d_cyc) begin
            $display("?  Speedup ratio  : %.2fx faster                            ?",
                     1.0*d_cyc/s_cyc);
            $display("?  Cycle saving   : %0d cycles (%0d%% reduction)              ?",
                     d_cyc-s_cyc, 100*(d_cyc-s_cyc)/d_cyc);
            $display("?  TRUE CYCLE SKIPPING CONFIRMED via Sparsewise Dataflow   ?");
        end else begin
            $display("?  NOTE: cycle counts equal - check NNZ / index_flat       ?");
        end
        $display("????????????????????????????????????????????????????????????????\n");

        // ==============================================================
        // TEST 3: SPARSE different seed (verify consistency)
        // ==============================================================
        $display("??????????????????????????????????????????????????????????");
        $display("  TEST 3: SPARSE (seed=99999, max pool)");
        $display("??????????????????????????????????????????????????????????");
        run_pass(1'b1, 32'd99999, 2'b00,
                 s_mac, s_gated, s_cyc, s_tb_cyc, s_elapsed);
        print_metrics(s_mac, s_gated, s_cyc, s_tb_cyc, 1'b1, s_elapsed);
        $display("");

        // ==============================================================
        // TEST 4: DENSE average pooling
        // ==============================================================
        $display("??????????????????????????????????????????????????????????");
        $display("  TEST 4: DENSE average pooling (seed=55555)");
        $display("??????????????????????????????????????????????????????????");
        run_pass(1'b0, 32'd55555, 2'b01,
                 d_mac, d_gated, d_cyc, d_tb_cyc, d_elapsed);
        print_metrics(d_mac, d_gated, d_cyc, d_tb_cyc, 1'b0, d_elapsed);
        $display("");

        // ==============================================================
        // TEST 5: SPARSE min pooling
        // ==============================================================
        $display("??????????????????????????????????????????????????????????");
        $display("  TEST 5: SPARSE min pooling (seed=55555)");
        $display("??????????????????????????????????????????????????????????");
        run_pass(1'b1, 32'd55555, 2'b10,
                 s_mac, s_gated, s_cyc, s_tb_cyc, s_elapsed);
        print_metrics(s_mac, s_gated, s_cyc, s_tb_cyc, 1'b1, s_elapsed);
        $display("");

        // ==============================================================
        // FINAL REPORT SUMMARY
        // ==============================================================
        $display("????????????????????????????????????????????????????????????????");
        $display("?         FINAL PROJECT REPORT METRICS SUMMARY                 ?");
        $display("????????????????????????????????????????????????????????????????");
        $display("?  Metric                              Value                   ?");
        $display("?  ??????????????????????????????????????????????????????????  ?");
        $display("?  Clock frequency                     100 MHz                 ?");
        $display("?  Clock period                        10 ns                   ?");
        $display("?  Input size                          6x6 = 36 activations   ?");
        $display("?  Kernel size                         3x3 = 9 weights        ?");
        $display("?  Weight sparsity (zeros)             56%% (5 of 9)           ?");
        $display("?  Output feature map                  4x4 = 16 windows       ?");
        $display("?  Dense cycle count                   %4d cycles             ?", d_cyc);
        $display("?  Sparse cycle count                  %4d cycles             ?", s_cyc);
        $display("?  Cycle reduction                     %4d%% (%0d cycles)        ?",
                 (d_cyc>0) ? 100*(d_cyc-s_cyc)/d_cyc : 0, d_cyc-s_cyc);
        $display("?  Dense latency                       %4d ns                 ?",
                 d_cyc*CLK_PERIOD_NS);
        $display("?  Sparse latency                      %4d ns                 ?",
                 s_cyc*CLK_PERIOD_NS);
        $display("?  Dense throughput                    %.3f MACs/cycle       ?",
                 (d_cyc>0) ? 1.0*d_mac/d_cyc : 0.0);
        $display("?  Sparse throughput                   %.3f MACs/cycle       ?",
                 (s_cyc>0) ? 1.0*s_mac/s_cyc : 0.0);
        $display("?  Dense CPI                           %.2f cycles/window    ?",
                 1.0*d_cyc/NUM_WINDOWS);
        $display("?  Sparse CPI                          %.2f cycles/window    ?",
                 1.0*s_cyc/NUM_WINDOWS);
        $display("????????????????????????????????????????????????????????????????");
        $display("?  Hardware Utilization (from Vivado Synthesis):               ?");
        $display("?    LUT  : see Vivado Report Utilization                      ?");
        $display("?    FF   : see Vivado Report Utilization                      ?");
        $display("?    DSP  : see Vivado Report Utilization                      ?");
        $display("?  Power (from Vivado Report Power after Synthesis):           ?");
        $display("?    Dynamic Power : see Vivado Report Power                   ?");
        $display("?    Static Power  : see Vivado Report Power                   ?");
        $display("????????????????????????????????????????????????????????????????");
        $display("\nSimulation complete at time %0t", $time);
        $finish;
    end

    // =========================================================================
    // Waveform monitors
    // =========================================================================
    always @(posedge clk) begin
        if (valid_out)
            $display("  [POOL_OUT] data=%h  t=%0t", data_out, $time);
        if (done)
            $display("  [DONE] t=%0t  mac=%0d  gated=%0d  cycles=%0d",
                     $time, total_mac_ops, total_gate_ops, cycle_count);
    end

endmodule
