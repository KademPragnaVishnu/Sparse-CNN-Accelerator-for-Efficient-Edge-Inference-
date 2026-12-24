`timescale 1ns / 1ps
module quantizer #(
    parameter N = 16,
    parameter Q = 12
)(
    input  [N-1:0] din,
    output [N-1:0] dout
);
    assign dout = {din[N-1], din[N-2:Q-1], {(Q-1){1'b0}}};
endmodule
