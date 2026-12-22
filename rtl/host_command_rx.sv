// AI-assisted extension: custom host protocol (not the servo bus protocol).
// A5 5A Xlo Xhi Ylo Yhi Zlo Zhi FLAGS CHECKSUM. Signed mm, flags[0]=close.
// Byte-level timeout lets parser recover after interrupted frames.
module host_command_rx #(
    parameter int TIMEOUT_CYCLES=1_000_000
)(
    input logic clk,rst,byte_valid,framing_error,
    input logic [7:0] data,
    output logic command_valid,command_error,close_gripper,
    output logic signed [15:0] x_mm,y_mm,z_mm
);
    logic [3:0] index;
    logic [31:0] timer;
    logic [7:0] sum,flags;
    logic [15:0] x,y,z;
    always_ff @(posedge clk) begin
        if(rst)begin index<=0;timer<=0;sum<=0;flags<=0;x<=0;y<=0;z<=0;
            command_valid<=0;command_error<=0;close_gripper<=0;x_mm<=0;y_mm<=0;z_mm<=0;end
        else begin
            command_valid<=0;command_error<=0;
            if(framing_error)begin index<=0;timer<=0;command_error<=1;end
            else if(byte_valid)begin
                timer<=0;
                case(index)
                    0:if(data==8'ha5)index<=1;
                    1:if(data==8'h5a)begin index<=2;sum<=0;end else index<=(data==8'ha5)?1:0;
                    2:begin x[7:0]<=data;sum<=sum+data;index<=3;end
                    3:begin x[15:8]<=data;sum<=sum+data;index<=4;end
                    4:begin y[7:0]<=data;sum<=sum+data;index<=5;end
                    5:begin y[15:8]<=data;sum<=sum+data;index<=6;end
                    6:begin z[7:0]<=data;sum<=sum+data;index<=7;end
                    7:begin z[15:8]<=data;sum<=sum+data;index<=8;end
                    8:begin flags<=data;sum<=sum+data;index<=9;end
                    9:begin
                        if(data==~sum && flags[7:1]==0)begin
                            x_mm<=$signed(x);y_mm<=$signed(y);z_mm<=$signed(z);
                            close_gripper<=flags[0];command_valid<=1;
                        end else command_error<=1;
                        index<=0;
                    end
                    default:index<=0;
                endcase
            end else if(index!=0)begin
                if(timer>=TIMEOUT_CYCLES-1)begin index<=0;timer<=0;command_error<=1;end
                else timer<=timer+1'b1;
            end
        end
    end
endmodule
