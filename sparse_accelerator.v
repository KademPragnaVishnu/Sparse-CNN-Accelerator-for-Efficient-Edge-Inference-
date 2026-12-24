`timescale 1ns / 1ps
// =============================================================================
// sparse_accelerator.v  -  Paper-Based Sparse CNN Accelerator (FIXED)
//
// Based on Zhu et al. IEEE TVLSI 2020
//
// Architecture:
//   Serial activation input -> Line buffer -> VGM -> PU (M PEs + zero-gating)
//   -> ReLU -> Pooler -> data_out
//
// Key differences from Project 2's convolver:
//   1. VGM selects activations using CSR step-index (skips zero-weight positions)
//   2. PE has explicit zero-value discriminator (gate_count tracks gated cycles)
//   3. Weights fed via weight_flat bus in CSR-compressed form
//   4. index_flat gives step-index per weight (shapewise pruning structure)
//
// FIXED issues:
//   - DONE state loops back to IDLE so simulation terminates
//   - output_counter increment logic uses +1 check before incrementing
//   - wgt_idx resets to 0 after each window
//   - All counters properly reset in IDLE
// =============================================================================

module sparse_accelerator #(
    parameter N       = 16,
    parameter Q       = 12,
    parameter n       = 6,
    parameter k       = 3,
    parameter p       = 2,
    parameter s       = 1,
    parameter M       = 4,
    parameter NUM_PU  = 1
)(
    input  wire             clk,
    input  wire             rst,
    input  wire             en,
    input  wire [N-1:0]     activation_in,

    // Weights in CSR format
    input  wire [(k*k*N)-1:0]  weight_flat,
    input  wire [(k*k*4)-1:0]  index_flat,   // step-index per weight (4-bit)
    input  wire [(k*4)-1:0]    r_pointer,    // nonzero count per kernel row
    input  wire [15:0]         offset,       // total nonzeros in channel

    input  wire             sparsity_mode,   // 1=sparse, 0=dense
    input  wire [1:0]       pool_type,

    output wire [N-1:0]     data_out,
    output wire             valid_out,
    output reg              done,

    output reg  [31:0]      total_mac_ops,
    output reg  [31:0]      total_gate_ops,
    output reg  [31:0]      cycle_count
);

// ---------------------------------------------------------------------------
// Line buffer (same principle as convolver's line buffer)
// ---------------------------------------------------------------------------
localparam LB_SIZE = (k-1)*n;

reg [N-1:0] line_buffer [LB_SIZE-1:0];
wire [N-1:0] window_buffer [k*k-1:0];


integer lb_i;
always @(posedge clk) begin
    if (rst) begin
        for (lb_i = 0; lb_i < LB_SIZE; lb_i = lb_i + 1)
            line_buffer[lb_i] <= 0;
    end else if (en && (state == LOAD)) begin
        for (lb_i = LB_SIZE-1; lb_i > 0; lb_i = lb_i - 1)
            line_buffer[lb_i] <= line_buffer[lb_i-1];
        line_buffer[0] <= activation_in;
    end
end

genvar gx, gy;
generate
    for (gy = 0; gy < k; gy = gy + 1) begin : wr
        for (gx = 0; gx < k; gx = gx + 1) begin : wc
            if (gy == k-1)
                assign window_buffer[gy*k+gx] = line_buffer[gx];
            else
                assign window_buffer[gy*k+gx] = line_buffer[gy*n+gx];
        end
    end
endgenerate

// ---------------------------------------------------------------------------
// States
// ---------------------------------------------------------------------------
localparam IDLE    = 3'd0,
           LOAD    = 3'd1,
           COMPUTE = 3'd2,
           FINISH  = 3'd3;

reg [2:0] state;

localparam integer NUM_OUT = (n-k+1)*(n-k+1);  // 16

// Counters
reg [7:0] input_counter;
reg [7:0] output_counter;
reg [2:0] row_counter;
reg [3:0] wgt_idx;       // 0 .. k*k-1

// Accumulator (one shared acc for this single-channel demo)
reg signed [2*N-1:0] acc;

// Current weight and index
wire [N-1:0] cur_weight = weight_flat[wgt_idx*N +: N];
wire [3:0]   cur_index  = index_flat [wgt_idx*4  +: 4];
wire         wgt_zero   = ($signed(cur_weight) == 0);

// Current activation (window element matching wgt_idx)
wire [N-1:0] cur_act    = window_buffer[wgt_idx];
wire         act_zero   = ($signed(cur_act) == 0);

// Skip condition
wire skip = sparsity_mode && (wgt_zero || act_zero);

//wire wgt_last = (wgt_idx == k*k - 1);
wire wgt_last = (wgt_idx >= k*k - 1);

// ---------------------------------------------------------------------------
// VGM activation row bus (broadcast M activations)
// For simplicity: VGM selects window[wgt_idx .. wgt_idx+M-1] (M=4 elements)
// ---------------------------------------------------------------------------
wire [M*N-1:0] sel_act_bus;
genvar gm;
generate
    for (gm = 0; gm < M; gm = gm + 1) begin : vgm_sel
        // Clamp index to k*k-1
        wire [3:0] eff_idx = ((wgt_idx + gm) < k*k) ?
                              (wgt_idx + gm) : (k*k - 1);
        assign sel_act_bus[gm*N +: N] = window_buffer[eff_idx];
    end
endgenerate

// Weight bus: broadcast cur_weight to all M PEs
wire [M*N-1:0] weight_bus_pu;
genvar gw;
generate
    for (gw = 0; gw < M; gw = gw + 1) begin : wbus
        assign weight_bus_pu[gw*N +: N] = cur_weight;
    end
endgenerate

// PU flush signal
reg pu_flush;

// PU outputs
wire [M*N-1:0] pu_out_act;
wire [M-1:0]   pu_out_valid;
wire [31:0]    pu_mac, pu_gate;

pu #(.N(N), .Q(Q), .M(M)) pu_inst (
    .clk         (clk),
    .rst         (rst),
    .en          (en),
    .sel_act     (sel_act_bus),
    .act_valid   (state == COMPUTE && row_counter >= k-1 && !skip),
    .weight_bus  (weight_bus_pu),
    .weight_valid(!wgt_zero || !sparsity_mode),
    .flush       (pu_flush),
    .out_act     (pu_out_act),
    .out_valid   (pu_out_valid),
    .total_mac   (pu_mac),
    .total_gate  (pu_gate)
);

// Pooling
wire pool_done_w;
pooler #(.N(N), .m(n-k+1), .p(p)) pool_inst (
    .clk      (clk),
    .rst      (rst),
    .en       (|pu_out_valid),
    .data_in  (pu_out_act[N-1:0]),
    .pool_type(pool_type),
    .data_out (data_out),
    .valid_out(valid_out),
    .done     (pool_done_w)
);

// ---------------------------------------------------------------------------
// Main FSM
// ---------------------------------------------------------------------------
always @(posedge clk) begin
    if (rst) begin
        state          <= IDLE;
        input_counter  <= 0;
        output_counter <= 0;
        row_counter    <= 0;
        wgt_idx        <= 0;
        acc            <= 0;
        pu_flush       <= 0;
        done           <= 0;
        total_mac_ops  <= 0;
        total_gate_ops <= 0;
        cycle_count    <= 0;
    end else if (en) begin
        pu_flush <= 0;

        case (state)
            // ----------------------------------------------------------------
            IDLE: begin
                done           <= 0;
                input_counter  <= 0;
                output_counter <= 0;
                row_counter    <= 0;
                wgt_idx        <= 0;
                acc            <= 0;
                total_mac_ops  <= 0;
                total_gate_ops <= 0;
                cycle_count    <= 0;
                state          <= LOAD;
            end

            // ----------------------------------------------------------------
            LOAD: begin
                input_counter <= input_counter + 1;
                if ((input_counter % n) == n-1)
                    row_counter <= row_counter + 1;
                wgt_idx <= 0;
                acc     <= 0;

                if (row_counter >= k-1)
                    state <= COMPUTE;
                else if (input_counter == n*n - 1)
                    state <= COMPUTE;
            end

            // ----------------------------------------------------------------
            COMPUTE: begin
                if (row_counter >= k-1) begin
                    cycle_count <= cycle_count + 1;

                    if (!skip) begin
                        acc           <= acc +
                            (($signed(cur_act) * $signed(cur_weight)) >>> Q);
                        total_mac_ops <= total_mac_ops + 1;
                    end else begin
                        total_gate_ops <= total_gate_ops + 1;
                    end

                    if (wgt_last) begin
                        // Window done
                        pu_flush <= 1;
                        wgt_idx  <= 0;
                        acc      <= 0;

                        if (output_counter + 1 == NUM_OUT) begin
                            output_counter <= output_counter + 1;
                            state          <= FINISH;
                        end else if (((output_counter + 1) % (n-k+1)) == 0) begin
                            output_counter <= output_counter + 1;
                            state          <= LOAD;
                        end else begin
                            output_counter <= output_counter + 1;
                            // stay COMPUTE
                        end
                    end 
                    //else begin
                    //    wgt_idx <= wgt_idx + 1;
             //       end
                        else begin
    if (sparsity_mode) begin
        wgt_idx <= wgt_idx + cur_index + 1;
    end else begin
        wgt_idx <= wgt_idx + 1;
    end
end
             
                end
            end

            // ----------------------------------------------------------------
            FINISH: begin
                done  <= 1;
                state <= IDLE;
            end
        endcase
    end
end

// ---------------------------------------------------------------------------
// Debug display
// ---------------------------------------------------------------------------
always @(posedge clk) begin
    if (en) begin
        if (state == COMPUTE && row_counter >= k-1 && wgt_last)
            $display("  [SA] window=%0d  acc=%h  skip_total=%0d  mac_total=%0d  cycles=%0d",
                     output_counter, acc[N-1:0],
                     total_gate_ops, total_mac_ops, cycle_count);
        if (done)
            $display("  [SA] DONE: mac=%0d  gated=%0d  cycles=%0d  sparse=%0b",
                     total_mac_ops, total_gate_ops, cycle_count, sparsity_mode);
    end
end

endmodule
