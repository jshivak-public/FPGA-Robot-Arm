// AI-assisted integration project. Simulation-first; external calibration and
// board constraints are required. Default parameters prohibit all servo I/O.
module robot_arm_top #(
    parameter int CLOCK_HZ=100_000_000,
    parameter int HOST_BAUD=115200,
    parameter int SERVO_BAUD=1_000_000,
    parameter int MOTION_PERIOD=CLOCK_HZ/50,
    parameter int WRITE_GAP_CYCLES=CLOCK_HZ/1000,
    parameter int READ_TIMEOUT_CYCLES=CLOCK_HZ/500,
    parameter bit ALLOW_SERVO_IO=0,
    parameter bit ALLOW_WRITES=0,
    parameter int BASE_CENTER=2048,SHOULDER_CENTER=2048,ELBOW_CENTER=2048,
    parameter int BASE_DIR=1,SHOULDER_DIR=1,ELBOW_DIR=1,
    parameter logic [15:0] GRIPPER_OPEN=16'd2048,GRIPPER_CLOSED=16'd2048,
    parameter int STARTUP_TOLERANCE_COUNTS=16
)(
    input logic clk,rst,arm_enable,
    input logic host_rx,servo_rx,
    output logic host_tx,servo_tx,servo_tx_enable,
    output logic moving,accepted_target,goal_valid,servo_fault,commissioned,
    output logic signed [15:0] current_base_q7,current_shoulder_q7,current_elbow_q7,
    output logic [3:0] feedback_valid,feedback_error,
    output logic [15:0] measured_base,measured_shoulder,measured_elbow,measured_gripper,
    output logic [15:0] gripper_setpoint
);
    logic [7:0] host_data;
    logic host_byte,host_framing,cmd_valid,cmd_error,cmd_close;
    logic signed [15:0] cmd_x,cmd_y,cmd_z;
    logic ik_start,ik_busy,ik_done,ik_valid,limit_valid,pending,pending_close;
    logic signed [15:0] ik_b,ik_s,ik_e;
    logic [31:0] tick_count;
    logic tick,plan_done,plan_update_busy;
    logic [15:0] pos_b,pos_s,pos_e;
    logic metasync,enable_sync,io_active;
    logic bus_busy,bus_done,bus_start;
    logic status_start,status_busy;
    logic [7:0] status_code,status_flags;
    assign tick=(tick_count==MOTION_PERIOD-1);
    assign io_active=ALLOW_SERVO_IO&&enable_sync;
    assign bus_start=io_active&&!servo_fault&&!bus_busy&&tick;
    assign status_flags={4'b0,commissioned,servo_fault,moving,goal_valid};
    function automatic logic near_counts(input logic [15:0] a,b);
        logic signed [16:0] diff;
        begin
            diff=$signed({1'b0,a})-$signed({1'b0,b});
            near_counts=int'(diff)<=STARTUP_TOLERANCE_COUNTS && int'(diff)>=-STARTUP_TOLERANCE_COUNTS;
        end
    endfunction
    uart_rx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(HOST_BAUD)) host_receiver(
        .clk(clk),.rst(rst),.rx_serial(host_rx),.data(host_data),.data_valid(host_byte),.framing_error(host_framing));
    host_command_rx #(.TIMEOUT_CYCLES(CLOCK_HZ/100)) decoder(
        .clk(clk),.rst(rst),.byte_valid(host_byte),.framing_error(host_framing),.data(host_data),
        .command_valid(cmd_valid),.command_error(cmd_error),.close_gripper(cmd_close),
        .x_mm(cmd_x),.y_mm(cmd_y),.z_mm(cmd_z));
    ik_3d solver(.clk(clk),.rst(rst),.start(ik_start),.x_mm(cmd_x),.y_mm(cmd_y),.z_mm(cmd_z),
        .busy(ik_busy),.done(ik_done),.valid(ik_valid),.base_q7(ik_b),.shoulder_q7(ik_s),.elbow_q7(ik_e));
    joint_limits limits(.ik_valid(ik_valid),.base_q7(ik_b),.shoulder_q7(ik_s),.elbow_q7(ik_e),.valid(limit_valid));
    trajectory_planner planner(.clk(clk),.rst(rst),.start(ik_done&&limit_valid),
        .tick(tick&&(!io_active||!ALLOW_WRITES||commissioned)&&!servo_fault),
        .target_base(ik_b),.target_shoulder(ik_s),.target_elbow(ik_e),
        .current_base(current_base_q7),.current_shoulder(current_shoulder_q7),
        .current_elbow(current_elbow_q7),.moving(moving),.done(plan_done),.update_busy(plan_update_busy));
    servo_position_map #(.CENTER(BASE_CENTER),.DIRECTION(BASE_DIR)) base_map(.angle_q7(current_base_q7),.position(pos_b));
    servo_position_map #(.CENTER(SHOULDER_CENTER),.DIRECTION(SHOULDER_DIR)) shoulder_map(.angle_q7(current_shoulder_q7),.position(pos_s));
    servo_position_map #(.CENTER(ELBOW_CENTER),.DIRECTION(ELBOW_DIR)) elbow_map(.angle_q7(current_elbow_q7),.position(pos_e));
    servo_bus_master #(.CLOCK_HZ(CLOCK_HZ),.BAUD(SERVO_BAUD),.WRITE_GAP_CYCLES(WRITE_GAP_CYCLES),
        .READ_TIMEOUT_CYCLES(READ_TIMEOUT_CYCLES)) bus_master(
        .clk(clk),.rst(rst),.abort(!io_active||servo_fault),.start(bus_start),
        .write_enable(ALLOW_WRITES&&commissioned&&goal_valid),
        .base_pos(pos_b),.shoulder_pos(pos_s),.elbow_pos(pos_e),.gripper_pos(gripper_setpoint),
        .bus_rx(servo_rx),.bus_tx(servo_tx),.bus_tx_en(servo_tx_enable),.busy(bus_busy),.done(bus_done),
        .feedback_valid(feedback_valid),.feedback_error(feedback_error),
        .feedback_base(measured_base),.feedback_shoulder(measured_shoulder),
        .feedback_elbow(measured_elbow),.feedback_gripper(measured_gripper));
    host_status_tx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(HOST_BAUD)) reply(
        .clk(clk),.rst(rst),.start(status_start),.code(status_code),.flags(status_flags),
        .tx(host_tx),.busy(status_busy));
    always_ff @(posedge clk)begin
        if(rst)begin
            metasync<=0;enable_sync<=0;tick_count<=0;
            ik_start<=0;pending<=0;pending_close<=0;goal_valid<=0;accepted_target<=0;
            gripper_setpoint<=GRIPPER_OPEN;servo_fault<=0;commissioned<=0;
            status_start<=0;status_code<=0;
        end else begin
            metasync<=arm_enable;enable_sync<=metasync;
            if(tick)tick_count<=0;else tick_count<=tick_count+1'b1;
            ik_start<=0;accepted_target<=0;status_start<=0;
            if(!io_active)commissioned<=0;
            if(bus_done && io_active)begin
                if(feedback_valid!=4'hf || feedback_error!=0)begin
                    servo_fault<=1;commissioned<=0;
                end else if(ALLOW_WRITES&&!commissioned)begin
                    // Refuse initial writes unless all encoders match current modeled pose.
                    if(near_counts(measured_base,pos_b)&&near_counts(measured_shoulder,pos_s)&&
                        near_counts(measured_elbow,pos_e)&&near_counts(measured_gripper,GRIPPER_OPEN))
                        commissioned<=1;
                    else begin
                        servo_fault<=1;commissioned<=0;
                        if(!status_busy)begin status_start<=1;status_code<=8'd6;end
                    end
                end
            end
            if(cmd_valid)begin
                if(!pending&&!ik_busy)begin ik_start<=1;pending<=1;pending_close<=cmd_close;end
                else if(!status_busy)begin status_start<=1;status_code<=8'd3;end
            end
            if(cmd_error && !status_busy)begin status_start<=1;status_code<=8'd4;end
            if(plan_done && !status_busy)begin status_start<=1;status_code<=8'd5;end
            if(ik_done)begin
                pending<=0;
                if(limit_valid)begin
                    goal_valid<=1;accepted_target<=1;
                    gripper_setpoint<=pending_close?GRIPPER_CLOSED:GRIPPER_OPEN;
                end
                if(!status_busy)begin
                    status_start<=1;
                    status_code<=!ik_valid?8'd1:(!limit_valid?8'd2:8'd0);
                end
            end
            if(bus_done&&io_active&&(feedback_valid!=4'hf||feedback_error!=0)&&!status_busy)begin
                status_start<=1;status_code<=8'd6;
            end
        end
    end
endmodule
