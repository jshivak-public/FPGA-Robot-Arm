`timescale 1ns/1ps
// AI-assisted check of the production clock/host baud pair (100 MHz / 115200).
module tb_host_uart;
    localparam int CLOCK_HZ=100_000_000,BAUD=115200,CPB=(CLOCK_HZ+BAUD/2)/BAUD;
    logic clk=0,rst=1,rx=1,byte_valid,framing,cmd_valid,cmd_error,close;
    logic [7:0] data;
    logic signed [15:0] x,y,z;
    integer accepted=0,errors=0;
    always #5 clk=~clk;
    uart_rx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD)) receiver(.clk(clk),.rst(rst),.rx_serial(rx),
        .data(data),.data_valid(byte_valid),.framing_error(framing));
    host_command_rx #(.TIMEOUT_CYCLES(CLOCK_HZ/100)) decoder(.clk(clk),.rst(rst),.byte_valid(byte_valid),
        .framing_error(framing),.data(data),.command_valid(cmd_valid),.command_error(cmd_error),
        .close_gripper(close),.x_mm(x),.y_mm(y),.z_mm(z));
    always @(posedge clk)if(!rst)begin
        if(cmd_valid)accepted<=accepted+1;
        if(cmd_error)errors<=errors+1;
    end
    task automatic send_byte(input logic [7:0] v);
        rx=0;repeat(CPB)@(negedge clk);
        for(int i=0;i<8;i++)begin rx=v[i];repeat(CPB)@(negedge clk);end
        rx=1;repeat(CPB)@(negedge clk);
    endtask
    task automatic request;
        logic [7:0] checksum;
        checksum=~(8'h82+8'h00+8'ha6+8'hff+8'h78+8'h00+8'h01);
        send_byte(8'ha5);send_byte(8'h5a);send_byte(8'h82);send_byte(0);
        send_byte(8'ha6);send_byte(8'hff);send_byte(8'h78);send_byte(0);send_byte(1);send_byte(checksum);
    endtask
    initial begin
        repeat(5)@(negedge clk);rst=0;
        request();repeat(20)@(negedge clk);
        if(accepted!=1||x!=130||y!=-90||z!=120||!close)$fatal(1,"115200 command failed");
        send_byte(8'ha5);send_byte(8'h5a);send_byte(8'h01);
        repeat(CLOCK_HZ/100+100)@(negedge clk);
        if(errors!=1)$fatal(1,"incomplete host packet timeout not detected");
        request();repeat(20)@(negedge clk);
        if(accepted!=2)$fatal(1,"host parser did not recover after timeout");
        $display("PASS tb_host_uart: actual 100MHz/115200, signed payload and timeout recovery");$finish;
    end
    initial begin #20000000;$fatal(1,"timeout");end
endmodule
