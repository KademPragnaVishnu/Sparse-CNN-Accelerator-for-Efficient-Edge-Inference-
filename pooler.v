`timescale 1ns / 1ps
// pooler.v for Project 1 (paper-based sparse accelerator)
module pooler #(
    parameter N = 16,
    parameter m = 4,
    parameter p = 2
)(
    input  wire         clk,
    input  wire         rst,
    input  wire         en,
    input  wire [N-1:0] data_in,
    input  wire [1:0]   pool_type,
    output reg  [N-1:0] data_out,
    output reg          valid_out,
    output reg          done
);
    reg [N-1:0] pool_buffer [p*p-1:0];
    reg [$clog2(m*m)-1:0]          input_counter;
    reg [$clog2((m/p)*(m/p))-1:0]  output_counter;
    localparam IDLE=2'b00, LOAD=2'b01, COMPUTE=2'b10, DONE_S=2'b11;
    reg [1:0] state, next_state;
    integer i;

    reg [N-1:0] pool_result;
    always @(*) begin
        case (pool_type)
            2'b00: begin
                pool_result = pool_buffer[0];
                for (i=1;i<p*p;i=i+1)
                    if ($signed(pool_buffer[i]) > $signed(pool_result))
                        pool_result = pool_buffer[i];
            end
            2'b01: begin
                pool_result = 0;
                for (i=0;i<p*p;i=i+1) pool_result = pool_result + pool_buffer[i];
                pool_result = pool_result / (p*p);
            end
            2'b10: begin
                pool_result = pool_buffer[0];
                for (i=1;i<p*p;i=i+1)
                    if ($signed(pool_buffer[i]) < $signed(pool_result))
                        pool_result = pool_buffer[i];
            end
            default: pool_result = pool_buffer[0];
        endcase
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state<=IDLE; input_counter<=0; output_counter<=0;
            valid_out<=0; done<=0; data_out<=0;
            for (i=0;i<p*p;i=i+1) pool_buffer[i]<=0;
        end else begin
            state <= next_state;
            case (state)
                IDLE: if(en) begin input_counter<=0; output_counter<=0; valid_out<=0; done<=0; end
                LOAD: if(en) begin pool_buffer[input_counter]<=data_in; input_counter<=input_counter+1; valid_out<=0; end
                COMPUTE: begin data_out<=pool_result; valid_out<=1; output_counter<=output_counter+1; end
                DONE_S: begin done<=1; valid_out<=0; end
            endcase
        end
    end

    always @(*) begin
        case (state)
            IDLE:    next_state = en ? LOAD : IDLE;
            LOAD:    next_state = (input_counter == p*p-1) ? COMPUTE : LOAD;
            COMPUTE: next_state = (output_counter == (m/p)*(m/p)-1) ? DONE_S : LOAD;
            DONE_S:  next_state = IDLE;
            default: next_state = IDLE;
        endcase
    end
endmodule
