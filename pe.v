`timescale 1ns / 1ps
// =============================================================================
// pe.v  –  Processing Element with Zero-Gating
//
// Based on: Zhu et al., IEEE TVLSI 2020, Section IV-A-3 (PU / PE description)
//
// Each PE performs: psum += (activation × weight) >> Q
//
// Zero-gating: when the selected activation == 0, the multiplier clock-enable
// is deasserted.  This saves switching power (dynamic power reduction).
// The discriminator output is the gate signal.
//
// The partial sum is stored locally in PSB (partial sum buffer).
// When flush=1 the final partial sum is transferred to the output.
// =============================================================================

module pe #(
    parameter N = 16,    // data bit-width
    parameter Q = 12     // fractional bits
)(
    input  wire             clk,
    input  wire             rst,
    input  wire             en,
    input  wire [N-1:0]     activation,   // from VGM (one activation per PE)
    input  wire [N-1:0]     weight_in,    // nonzero weight for this PE
    input  wire             weight_valid, // weight is valid this cycle
    input  wire             flush,        // output final partial sum
    output reg  [N-1:0]     psum_out,     // partial sum output
    output reg              psum_valid,   // psum_out is valid
    // Metrics
    output reg  [31:0]      mac_count,    // total MACs executed (non-gated)
    output reg  [31:0]      gate_count    // times zero-gating fired
);

    // zero-value discriminator
    wire act_zero = ($signed(activation) == 0);
    // clock gate: do NOT compute if activation is zero
    wire mac_en   = en && weight_valid && !act_zero;

    // Partial sum buffer
    reg signed [2*N-1:0] psb;

    always @(posedge clk) begin
        if (rst) begin
            psb        <= 0;
            psum_out   <= 0;
            psum_valid <= 0;
            mac_count  <= 0;
            gate_count <= 0;
        end else begin
            if (flush) begin
                psum_out   <= psb[N-1:0];
                psum_valid <= 1;
                psb        <= 0;          // reset for next output activation
            end else begin
                psum_valid <= 0;
                if (en && weight_valid && act_zero) begin
                    // Zero-gating fires: skip multiply, count gated cycle
                    gate_count <= gate_count + 1;
                end else if (mac_en) begin
                    // Perform MAC
                    psb       <= psb + (($signed(activation) * $signed(weight_in)) >>> Q);
                    mac_count <= mac_count + 1;
                end
            end
        end
    end

endmodule
