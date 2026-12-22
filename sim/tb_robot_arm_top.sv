`timescale 1ns/1ps
// AI-assisted system simulation: PC UART -> decoder -> real IK -> planner.
module tb_robot_arm_top;
    localparam int CLOCK_HZ=10_000_000,HOST_BAUD=1_000_000,CPB=10;
    logic clk=0,rst=1,rx=1,tx,servo_tx,de,moving,accepted,goal,fault,commissioned;
    logic signed [15:0] b,s,e;
    logic [15:0] grip;
    integer accepted_count=0;
    logic [7:0] reply_data;
    logic reply_valid,reply_error;
    logic [7:0] reply_buf[0:4];
    integer reply_index=0;
    logic [7:0] last_code=255;
    integer replies=0;
    always #50 clk=~clk;
    robot_arm_top #(.CLOCK_HZ(CLOCK_HZ),.HOST_BAUD(HOST_BAUD),.MOTION_PERIOD(200),
        .GRIPPER_OPEN(16'd1800),.GRIPPER_CLOSED(16'd2200))
        dut(.clk(clk),.rst(rst),.arm_enable(1'b1),.host_rx(rx),.servo_rx(1'b1),
        .host_tx(tx),.servo_tx(servo_tx),.servo_tx_enable(de),.moving(moving),.accepted_target(accepted),
        .goal_valid(goal),.servo_fault(fault),.commissioned(commissioned),
        .current_base_q7(b),.current_shoulder_q7(s),.current_elbow_q7(e),
        .feedback_valid(),.feedback_error(),.measured_base(),.measured_shoulder(),.measured_elbow(),
        .measured_gripper(),.gripper_setpoint(grip));
    uart_rx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(HOST_BAUD)) monitor(.clk(clk),.rst(rst),.rx_serial(tx),
        .data(reply_data),.data_valid(reply_valid),.framing_error(reply_error));
    always @(posedge clk)if(!rst)begin
        if(de)$fatal(1,"default safety gate allowed servo TX");
        if(accepted)accepted_count<=accepted_count+1;
        if(reply_error)$fatal(1,"host reply framing");
        if(reply_valid)begin
            reply_buf[reply_index]=reply_data;
            if(reply_index==4)begin
                if(reply_buf[0]!=8'h5a||reply_buf[1]!=8'ha5||reply_buf[4]!==~(reply_buf[2]+reply_buf[3]))
                    $fatal(1,"host reply checksum");
                last_code<=reply_buf[2];replies<=replies+1;reply_index<=0;
            end else reply_index<=reply_index+1;
        end
    end
    task automatic send_byte(input logic [7:0] v);
        rx=0;repeat(CPB)@(negedge clk);
        for(int i=0;i<8;i++)begin rx=v[i];repeat(CPB)@(negedge clk);end
        rx=1;repeat(CPB)@(negedge clk);
    endtask
    task automatic command(input logic signed [15:0] x,y,z,input bit close,input bit corrupt);
        logic [7:0] chksum,flags;
        flags={7'b0,close};chksum=~(x[7:0]+x[15:8]+y[7:0]+y[15:8]+z[7:0]+z[15:8]+flags);
        @(negedge clk);send_byte(8'ha5);send_byte(8'h5a);
        send_byte(x[7:0]);send_byte(x[15:8]);send_byte(y[7:0]);send_byte(y[15:8]);
        send_byte(z[7:0]);send_byte(z[15:8]);send_byte(flags);send_byte(corrupt?chksum^8'h01:chksum);
    endtask
    task automatic expect_reply(input int code);
        integer previous;
        previous=replies;wait(replies>previous);@(negedge clk);
        if(last_code!=8'(code))$fatal(1,"expected status %0d got %0d",code,last_code);
    endtask
    initial begin
        repeat(5)@(negedge clk);rst=0;
        command(130,0,120,1,0);expect_reply(0);
        wait(!moving);repeat(600)@(negedge clk);
        if(!goal||accepted_count!=1||b!=0||s!=0||e!=11520||grip!=2200)$fatal(1,"valid goal mismatch %0d %0d %0d",b,s,e);
        command(251,0,0,0,0);expect_reply(1);
        command(-130,0,120,0,0);expect_reply(2);
        command(130,0,120,0,1);expect_reply(4);
        if(accepted_count!=1||grip!=2200||e!=11520)$fatal(1,"invalid command changed accepted target");
        $display("PASS tb_robot_arm_top: host UART/status, arbitrary IK, trajectory, invalid target/checksum, safe default I/O disabled");$finish;
    end
    initial begin #10000000;$fatal(1,"timeout");end
endmodule
