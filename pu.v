`timescale 1ns / 1ps
// =============================================================================
// pu.v  -  Processing Unit  (M PEs + ReLU outputs)
// Based on Zhu et al. IEEE TVLSI 2020 Section IV-A-3
// =============================================================================

module pu #(
    parameter N = 16,
    parameter Q = 12,
    parameter M = 4
)(
    input  wire             clk,
    input  wire             rst,
    input  wire             en,
    input  wire [M*N-1:0]   sel_act,       // from VGM: M activations
    input  wire             act_valid,
    input  wire [M*N-1:0]   weight_bus,    // M weights (one per PE)
    input  wire             weight_valid,
    input  wire             flush,
    output wire [M*N-1:0]   out_act,
    output wire [M-1:0]     out_valid,
    output reg  [31:0]      total_mac,
    output reg  [31:0]      total_gate
);

    wire [N-1:0]  psum_out  [M-1:0];
    wire [M-1:0]  psum_vld;
    wire [31:0]   mac_cnt   [M-1:0];
    wire [31:0]   gate_cnt  [M-1:0];
    wire [N-1:0]  relu_out  [M-1:0];

    genvar gi;
    generate
        for (gi = 0; gi < M; gi = gi + 1) begin : pe_array
            pe #(.N(N), .Q(Q)) pe_inst (
                .clk         (clk),
                .rst         (rst),
                .en          (en && act_valid),
                .activation  (sel_act   [gi*N +: N]),
                .weight_in   (weight_bus[gi*N +: N]),
                .weight_valid(weight_valid),
                .flush       (flush),
                .psum_out    (psum_out[gi]),
                .psum_valid  (psum_vld[gi]),
                .mac_count   (mac_cnt[gi]),
                .gate_count  (gate_cnt[gi])
            );

            relu #(.N(N)) relu_i (
                .din_relu (psum_out[gi]),
                .dout_relu(relu_out[gi])
            );

            assign out_act  [gi*N +: N] = relu_out[gi];
            assign out_valid[gi]        = psum_vld[gi];
        end
    endgenerate

    // Parametric sum across PEs using integer loop
    integer pi;
    always @(*) begin
        total_mac  = 0;
        total_gate = 0;
        for (pi = 0; pi < M; pi = pi + 1) begin
            total_mac  = total_mac  + mac_cnt[pi];
            total_gate = total_gate + gate_cnt[pi];
        end
    end

endmodule
