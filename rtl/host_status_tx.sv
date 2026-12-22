// AI-assisted extension: acknowledgement/status, 5A A5 CODE FLAGS CHECKSUM.
// Busy events are dropped (host must serialize commands); no unbounded queue.
module host_status_tx #(
    parameter int CLOCK_HZ=100_000_000,BAUD=115200
)(
    input logic clk,rst,start,
    input logic [7:0] code,flags,
    output logic tx,busy
);
    typedef enum logic [1:0]{IDLE,SEND,WAIT_BYTE} state_t;
    state_t state;
    logic [2:0] index;
    logic [7:0] c,f,data;
    logic tx_busy,tx_done;
    assign busy=(state!=IDLE);
    always_comb case(index)
        0:data=8'h5a;1:data=8'ha5;2:data=c;3:data=f;4:data=~(c+f);default:data=0;
    endcase
    uart_tx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD)) tx_unit(
        .clk(clk),.rst(rst),.start(state==SEND&&!tx_busy),.data(data),.tx(tx),.busy(tx_busy),.done(tx_done));
    always_ff @(posedge clk)begin
        if(rst)begin state<=IDLE;index<=0;c<=0;f<=0;end
        else case(state)
            IDLE:if(start)begin c<=code;f<=flags;index<=0;state<=SEND;end
            SEND:if(!tx_busy)state<=WAIT_BYTE;
            WAIT_BYTE:if(tx_done)begin
                if(index==4)state<=IDLE;else begin index<=index+1'b1;state<=SEND;end
            end
            default:state<=IDLE;
        endcase
    end
endmodule
