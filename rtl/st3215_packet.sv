// AI-assisted extension: write position/time/speed or read present position.
// One packet at a time, LSB-first UART. Length includes instruction + checksum.
module st3215_packet #(
    parameter int CLOCK_HZ=100_000_000, BAUD=1_000_000
)(
    input logic clk,rst,start,is_read,
    input logic [7:0] servo_id,
    input logic [15:0] position,speed,
    output logic tx,busy,done
);
    typedef enum logic [1:0] {IDLE,SEND,WAIT_BYTE} state_t;
    state_t state;
    logic read_reg;
    logic [7:0] id_reg,index,byte_out,sum;
    logic [15:0] pose_reg,speed_reg;
    logic uart_start,uart_busy,uart_done;
    assign busy=(state!=IDLE);
    assign uart_start=(state==SEND)&&!uart_busy;
    uart_tx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD)) tx_unit(
        .clk(clk),.rst(rst),.start(uart_start),.data(byte_out),
        .tx(tx),.busy(uart_busy),.done(uart_done)
    );
    always_comb begin
        byte_out=0;
        sum=read_reg?(id_reg+8'h04+8'h02+8'h38+8'h02):
            (id_reg+8'h09+8'h03+8'h2a+pose_reg[7:0]+pose_reg[15:8]+speed_reg[7:0]+speed_reg[15:8]);
        case(index)
            0,1:byte_out=8'hff;
            2:byte_out=id_reg;
            3:byte_out=read_reg?8'h04:8'h09;
            4:byte_out=read_reg?8'h02:8'h03;
            5:byte_out=read_reg?8'h38:8'h2a;
            6:byte_out=read_reg?8'h02:pose_reg[7:0];
            7:byte_out=read_reg?~sum:pose_reg[15:8];
            8,9:byte_out=0;
            10:byte_out=speed_reg[7:0];
            11:byte_out=speed_reg[15:8];
            12:byte_out=~sum;
            default:byte_out=0;
        endcase
    end
    always_ff @(posedge clk) begin
        if(rst)begin state<=IDLE; read_reg<=0;id_reg<=0;index<=0;pose_reg<=0;speed_reg<=0;done<=0;end
        else begin
            done<=0;
            case(state)
                IDLE:if(start)begin read_reg<=is_read;id_reg<=servo_id;pose_reg<=position;speed_reg<=speed;index<=0;state<=SEND;end
                SEND:if(!uart_busy)state<=WAIT_BYTE;
                WAIT_BYTE:if(uart_done)begin
                    if((read_reg&&index==7)||(!read_reg&&index==12))begin done<=1;state<=IDLE;end
                    else begin index<=index+1'b1;state<=SEND;end
                end
                default:state<=IDLE;
            endcase
        end
    end
endmodule
