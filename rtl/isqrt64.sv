// AI-assisted extension: unsigned radix-2 integer square root, 32 cycles.
module isqrt64 (
    input logic clk, rst, start,
    input logic [63:0] radicand,
    output logic busy, done,
    output logic [31:0] root
);
    logic [63:0] bits;
    logic [65:0] rem, shifted_rem, trial;
    logic [31:0] partial, next_root;
    logic [5:0] count;
    always_comb begin
        shifted_rem = (rem << 2) | {64'b0,bits[63:62]};
        trial = {32'b0,partial,2'b01};
        next_root = partial << 1;
        if (shifted_rem >= trial) begin
            shifted_rem = shifted_rem - trial;
            next_root[0] = 1'b1;
        end
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            busy<=0; done<=0; root<=0; count<=0; bits<=0; rem<=0; partial<=0;
        end else begin
            done<=0;
            if (!busy && start) begin
                bits<=radicand; rem<=0; partial<=0; count<=0; busy<=1;
            end else if (busy) begin
                rem<=shifted_rem; partial<=next_root; bits<=bits<<2;
                if (count==31) begin root<=next_root; busy<=0; done<=1; end
                else count<=count+1'b1;
            end
        end
    end
endmodule
