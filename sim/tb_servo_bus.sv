`timescale 1ns/1ps
// AI-assisted serial-line behavioral servo emulator. Verifies actual wire bytes,
// TX direction, good responses, corrupted response and missing response.
module tb_servo_bus;
    localparam int CLOCK_HZ=10_000_000,BAUD=1_000_000,CPB=10;
    logic clk=0,rst=1,start=0,wr=1,rx=1,tx,de,busy,done;
    logic [3:0] ok,err;
    logic [15:0] fb,fs,fe,fg;
    logic [7:0] mon_data;
    logic mon_valid,mon_error;
    integer packets=0;
    always #50 clk=~clk;
    servo_bus_master #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD),.WRITE_GAP_CYCLES(100),.READ_TIMEOUT_CYCLES(1500))
        dut(.clk(clk),.rst(rst),.abort(1'b0),.start(start),.write_enable(wr),
        .base_pos(16'd2048),.shoulder_pos(16'd1024),.elbow_pos(16'd3072),.gripper_pos(16'd2200),
        .bus_rx(rx),.bus_tx(tx),.bus_tx_en(de),.busy(busy),.done(done),.feedback_valid(ok),
        .feedback_error(err),.feedback_base(fb),.feedback_shoulder(fs),.feedback_elbow(fe),.feedback_gripper(fg));
    uart_rx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD)) monitor(.clk(clk),.rst(rst),.rx_serial(tx),
        .data(mon_data),.data_valid(mon_valid),.framing_error(mon_error));
    task automatic receive_byte(output logic [7:0] v);
        @(posedge mon_valid);@(negedge clk);v=mon_data;
        if(!de||mon_error)$fatal(1,"TX direction or framing error");
    endtask
    task automatic send_byte(input logic [7:0] v);
        rx=0;repeat(CPB)@(negedge clk);
        for(int i=0;i<8;i++)begin rx=v[i];repeat(CPB)@(negedge clk);end
        rx=1;repeat(CPB)@(negedge clk);
    endtask
    task automatic packet(input int servo,input bit reading,input int expected_pos);
        logic [7:0] data[0:12],checksum;
        integer size;
        @(posedge de);size=reading?8:13;
        for(int i=0;i<size;i++)receive_byte(data[i]);
        if(data[0]!=8'hff||data[1]!=8'hff||data[2]!=8'(servo))$fatal(1,"header/ID error");
        checksum=0;for(int i=2;i<size-1;i++)checksum+=data[i];
        if(data[size-1]!==~checksum)$fatal(1,"bad TX checksum");
        if(reading)begin
            if(data[3]!=4||data[4]!=2||data[5]!=8'h38||data[6]!=2)$fatal(1,"READ packet mismatch");
        end else if(data[3]!=9||data[4]!=3||data[5]!=8'h2a||
          {data[7],data[6]}!=16'(expected_pos)||data[8]!=0||data[9]!=0||{data[11],data[10]}!=200)
            $fatal(1,"WRITE packet mismatch id=%0d",servo);
        wait(!de);packets++;
    endtask
    task automatic respond(input int servo,input int pos,input bit corrupt);
        logic [7:0] lo,hi,checksum;
        lo=8'(pos);hi=8'(pos>>8);checksum=~(8'(servo)+8'd4+lo+hi);
        repeat(10)@(negedge clk);
        send_byte(8'hff);send_byte(8'hff);send_byte(8'(servo));send_byte(4);
        send_byte(0);send_byte(lo);send_byte(hi);send_byte(corrupt?(checksum^8'h01):checksum);
    endtask
    task automatic launch(input bit writes);
        @(negedge clk);wr=writes;start=1;@(negedge clk);start=0;
    endtask
    initial begin
        repeat(4)@(negedge clk);rst=0;
        fork
            launch(1);
            begin
                packet(1,0,2048);packet(2,0,1024);packet(3,0,3072);packet(4,0,2200);
                for(int id=1;id<=4;id++)begin packet(id,1,0);respond(id,2000+id,0);end
            end
        join
        wait(done);@(negedge clk);
        if(ok!=4'hf||err!=0||fb!=2001||fs!=2002||fe!=2003||fg!=2004)$fatal(1,"feedback mismatch");
        fork
            launch(0);
            begin
                packet(1,1,0);respond(1,1000,0);
                packet(2,1,0);respond(2,1001,1);
                packet(3,1,0);// timeout: no reply
                packet(4,1,0);respond(4,1003,0);
            end
        join
        wait(done);@(negedge clk);
        if(ok!=4'b1001||err!=4'b0110||fb!=1000||fg!=1003)$fatal(1,"bad-response mask mismatch ok=%b err=%b",ok,err);
        $display("PASS tb_servo_bus: %0d wire packets, valid readback, checksum rejection and timeout",packets);$finish;
    end
    initial begin #10000000;$fatal(1,"timeout");end
endmodule
