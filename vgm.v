`timescale 1ns / 1ps
// =============================================================================
// vgm.v  –  Vector Generator Module
//
// Based on: Zhu et al., "An Efficient Hardware Accelerator for Structured Sparse
//           CNNs on FPGAs," IEEE TVLSI 2020.
//
// Function:
//   Receives a row of input activations from the activation buffer (ABin).
//   Uses a step-index (Index[]) to shift a sliding register (REG0) and select
//   the activation corresponding to each nonzero weight position.
//   Broadcasts the selected activation to all PEs.
//
// Parameters:
//   N     – data bit-width (16)
//   M     – number of PEs per PU (output activations per row tile)
//   R     – kernel size (3 for 3×3)
//   STRIDE– convolution stride
//
// Ports:
//   act_row_in  – (M-1+R)*N bits: one row of activations from ABin
//   index       – step index (how many zeros between this and prev nonzero weight)
//   new_row     – pulse: reload REG0 from REG1 (new kernel row)
//   act_row_new – next-row activations to pre-load into REG1
//   sel_act     – selected M activations broadcast to all PUs
// =============================================================================

module vgm #(
    parameter N      = 16,
    parameter M      = 4,     // PEs per PU
    parameter R      = 3,     // kernel size
    parameter STRIDE = 1
)(
    input  wire                       clk,
    input  wire                       rst,
    input  wire                       en,
    // activation row input (M-1+R elements wide)
    input  wire [(M-1+R)*N-1:0]       act_row_in,
    // index = number of zeros between consecutive nonzero weights in same row
    input  wire [3:0]                 index,
    // new_row: go to next kernel row  → reload REG0 from REG1
    input  wire                       new_row,
    input  wire [(M-1+R)*N-1:0]       act_row_new,   // pre-fetch for REG1
    // output: M selected activations → broadcast to all PUs
    output reg  [M*N-1:0]             sel_act,
    output reg                        sel_valid
);

    localparam BUF_DEPTH = M - 1 + R;   // = 6 for M=4, R=3

    // REG0: current row buffer
    reg [N-1:0] REG0 [BUF_DEPTH-1:0];
    // REG1: pre-fetched next row buffer
    reg [N-1:0] REG1 [BUF_DEPTH-1:0];

    // Shift pointer: how many positions to shift left in REG0
    reg [3:0] shift_count;

    integer i;

    // -------------------------------------------------------------------------
    // Load and shift logic
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < BUF_DEPTH; i = i + 1) begin
                REG0[i] <= 0;
                REG1[i] <= 0;
            end
            shift_count <= 0;
            sel_valid   <= 0;
        end else if (en) begin
            if (new_row) begin
                // Reload REG0 from REG1 (advance to next kernel row)
                for (i = 0; i < BUF_DEPTH; i = i + 1)
                    REG0[i] <= REG1[i];
                // Load REG1 with the next-row data
                for (i = 0; i < BUF_DEPTH; i = i + 1)
                    REG1[i] <= act_row_new[i*N +: N];
                shift_count <= 0;
            end else begin
                // Normal: shift REG0 left by (index+1) positions
                // Shift = advance pointer past 'index' zeros + land on nonzero
                for (i = 0; i < BUF_DEPTH-1; i = i + 1)
                    REG0[i] <= REG0[i + index + 1];
                // Fill high-end with zeros (they won't be selected)
                for (i = BUF_DEPTH - index - 1; i < BUF_DEPTH; i = i + 1)
                    REG0[i] <= 0;
                shift_count <= shift_count + index + 1;
            end

            // Initial load from act_row_in
            if (shift_count == 0 && !new_row) begin
                for (i = 0; i < BUF_DEPTH; i = i + 1)
                    REG0[i] <= act_row_in[i*N +: N];
            end

            // Select M activations at stride-spaced positions from REG0
            // position j → REG0[j * STRIDE]
            begin : sel_block
                integer j;
                for (j = 0; j < M; j = j + 1)
                    sel_act[j*N +: N] <= REG0[j * STRIDE];
            end
            sel_valid <= 1;
        end else begin
            sel_valid <= 0;
        end
    end

endmodule
