`timescale 1ns/1ps
// AI-assisted self-checking test.
module tb_motion;
    logic clk=0,rst=1,start=0,tick=0,moving,done,update_busy,limits_ok;
    logic signed [15:0] tb,ts,te,b,s,e;
    logic [15:0] pos;
    integer n,oldb,olds,olde;
    always #5 clk=~clk;
    trajectory_planner dut(.clk(clk),.rst(rst),.start(start),.tick(tick),
        .target_base(tb),.target_shoulder(ts),.target_elbow(te),.current_base(b),
        .current_shoulder(s),.current_elbow(e),.moving(moving),.done(done),.update_busy(update_busy));
    joint_limits limits(.ik_valid(1'b1),.base_q7(tb),.shoulder_q7(ts),.elbow_q7(te),.valid(limits_ok));
    servo_position_map mapper(.angle_q7(b),.position(pos));
    function automatic int ab(input int d);return d<0?-d:d;endfunction
    task automatic target(input int bb,ss,ee);
        @(negedge clk);tb=16'(bb);ts=16'(ss);te=16'(ee);start=1;
        @(negedge clk);start=0;
    endtask
    task automatic step;
        oldb=int'(b);olds=int'(s);olde=int'(e);
        @(negedge clk);tick=1;@(negedge clk);tick=0;
        while(update_busy)@(negedge clk);
        if(ab(int'(b)-oldb)>128||ab(int'(s)-olds)>128||ab(int'(e)-olde)>128)$fatal(1,"slew violation");
    endtask
    initial begin
        tb=0;ts=0;te=0;
        repeat(4)@(negedge clk);rst=0;
        target(90*128,-45*128,150*128);
        if(!limits_ok)$fatal(1,"Q9.7 must accept 150 deg");
        n=0;while(moving)begin step();n++;end
        if(n!=150||b!=tb||s!=ts||e!=te||pos!=3072)$fatal(1,"synchronized goal mismatch n=%0d",n);
        target(-90*128,0,0);
        n=0;while(moving)begin step();n++;end
        if(n!=180||b!=tb||s!=ts||e!=te||pos!=1024)$fatal(1,"reverse goal mismatch");
        target(0,0,150*128+1);if(limits_ok)$fatal(1,"limit should reject >150");
        target(0,0,0);
        repeat(3)step();
        target(-30*128,0,0);
        while(moving)step();
        if(b!=tb||s!=ts||e!=te)$fatal(1,"retarget failed");
        $display("PASS tb_motion: 150-degree range, synchronized slew, mapping, reverse and retarget");
        $finish;
    end
    initial begin #10000000;$fatal(1,"timeout");end
endmodule
