`timescale 1ns/1ps
// AI-assisted full-system bench with four idealized bus-servos; not physical validation.
module tb_integration;
    localparam int CLOCK=10_000_000, BAUD=1_000_000, CPB=10;
    logic clk=0,rst=1,host_rx=1,servo_rx=1,host_tx,servo_tx,de,moving,accept,goal,fault,commissioned;
    logic signed [15:0] b,s,e;
    logic [3:0] valid,error;
    logic [15:0] mb,ms,me,mg,grip;
    logic [7:0] mon_data;
    logic mon_valid,mon_error;
    logic inject_timeout=0;
    int positions[1:4]='{2048,2048,2048,2048};
    int reads=0,writes=0;
    always #50 clk=~clk;
    robot_arm_top #(.CLOCK_HZ(CLOCK),.HOST_BAUD(BAUD),.SERVO_BAUD(BAUD),.MOTION_PERIOD(14000),
        .WRITE_GAP_CYCLES(100),.READ_TIMEOUT_CYCLES(1500),
        .ALLOW_SERVO_IO(1),.ALLOW_WRITES(1),.GRIPPER_CLOSED(16'd2200))
        dut(.clk(clk),.rst(rst),.arm_enable(1'b1),.host_rx(host_rx),.servo_rx(servo_rx),
        .host_tx(host_tx),.servo_tx(servo_tx),.servo_tx_enable(de),.moving(moving),
        .accepted_target(accept),.goal_valid(goal),.servo_fault(fault),.commissioned(commissioned),
        .current_base_q7(b),.current_shoulder_q7(s),.current_elbow_q7(e),
        .feedback_valid(valid),.feedback_error(error),.measured_base(mb),.measured_shoulder(ms),
        .measured_elbow(me),.measured_gripper(mg),.gripper_setpoint(grip));
    uart_rx #(.CLOCK_HZ(CLOCK),.BAUD(BAUD)) monitor(
        .clk(clk),.rst(rst),.rx_serial(servo_tx),.data(mon_data),.data_valid(mon_valid),.framing_error(mon_error));
    task automatic tx_byte(input logic [7:0] v,input bit host);
        if(host)host_rx=0;else servo_rx=0;
        repeat(CPB)@(negedge clk);
        for(int i=0;i<8;i++)begin
            if(host)host_rx=v[i];else servo_rx=v[i];
            repeat(CPB)@(negedge clk);
        end
        if(host)host_rx=1;else servo_rx=1;
        repeat(CPB)@(negedge clk);
    endtask
    task automatic recv(output logic [7:0] v);
        @(posedge mon_valid);@(negedge clk);v=mon_data;
        if(!de||mon_error)$fatal(1,"servo TX error");
    endtask
    task automatic emulate_one;
        logic [7:0] data[0:12],checksum,lo,hi;
        int size,id,p;
        @(posedge de);
        for(int i=0;i<4;i++)recv(data[i]);
        size=int'(data[3])+4;
        if(size!=8&&size!=13)$fatal(1,"invalid ST length");
        for(int i=4;i<size;i++)recv(data[i]);
        checksum=0;for(int i=2;i<size-1;i++)checksum+=data[i];
        if(data[0]!=255||data[1]!=255||data[size-1]!==~checksum)$fatal(1,"servo packet damage");
        id=int'(data[2]);if(id<1||id>4)$fatal(1,"unknown ID");
        wait(!de);
        if(data[4]==3)begin
            if(!commissioned)$fatal(1,"write before startup feedback qualification");
            if(size!=13||data[5]!=8'h2a)$fatal(1,"bad write");
            positions[id]=int'({data[7],data[6]});writes++;
        end else begin
            if(size!=8||data[4]!=2||data[5]!=8'h38||data[6]!=2)$fatal(1,"bad read");
            reads++;
            if(!(inject_timeout&&id==2))begin
                p=positions[id];lo=8'(p);hi=8'(p>>8);checksum=~(8'(id)+8'd4+lo+hi);
                repeat(10)@(negedge clk);
                tx_byte(255,0);tx_byte(255,0);tx_byte(8'(id),0);tx_byte(4,0);
                tx_byte(0,0);tx_byte(lo,0);tx_byte(hi,0);tx_byte(checksum,0);
            end
        end
    endtask
    initial begin
        wait(!rst);
        forever emulate_one();
    end
    initial begin
        repeat(5)@(negedge clk);rst=0;
        wait(commissioned);@(negedge clk);
        if(reads!=4||writes!=0||valid!=15||fault)$fatal(1,"startup read-only qualification failed");
        // Host target: x=130, y=0, z=120, close=1. Checksum ~ (130+120+1) = 04.
        tx_byte(8'ha5,1);tx_byte(8'h5a,1);tx_byte(130,1);tx_byte(0,1);
        tx_byte(0,1);tx_byte(0,1);tx_byte(120,1);tx_byte(0,1);tx_byte(1,1);tx_byte(4,1);
        wait(goal);wait(writes>=8);wait(me>2048&&mg==2200);
        if(e<=0||b!=0||s!=0||fault)$fatal(1,"expected elbow/gripper commands");
        inject_timeout=1;
        wait(fault);@(negedge clk);
        if(commissioned||de||error[1]!=1'b1)$fatal(1,"fault did not inhibit subsequent I/O or retain diagnostics");
        repeat(30000)@(negedge clk);
        if(de)$fatal(1,"TX active after fault");
        $display("PASS tb_integration: startup read-only, host-generated motion, simulated feedback, timeout fault latch");$finish;
    end
    initial begin #30000000;$fatal(1,"timeout");end
endmodule
