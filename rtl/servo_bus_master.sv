// AI-assisted extension: single shared half-duplex master.
// External voltage-compatible direction-controlled transceiver is REQUIRED.
// Write ACKs, if configured, are discarded during write guard time.
// Full feedback snapshot: one READ of present-position register per ID.
module servo_bus_master #(
    parameter int CLOCK_HZ=100_000_000,BAUD=1_000_000,
    parameter int WRITE_GAP_CYCLES=CLOCK_HZ/1000, // 1 ms default
    parameter int READ_TIMEOUT_CYCLES=CLOCK_HZ/500, // 2 ms default
    parameter logic [15:0] GOAL_SPEED=16'd200
)(
    input logic clk,rst,abort,start,write_enable,
    input logic [15:0] base_pos,shoulder_pos,elbow_pos,gripper_pos,
    input logic bus_rx,
    output logic bus_tx,bus_tx_en,busy,done,
    output logic [3:0] feedback_valid,feedback_error,
    output logic [15:0] feedback_base,feedback_shoulder,feedback_elbow,feedback_gripper
);
    typedef enum logic [2:0]{IDLE,DRIVE,LAUNCH,WAIT_TX,WRITE_GAP,READ_WAIT,NEXT} state_t;
    state_t state;
    logic [1:0] joint;
    logic reading;
    logic [31:0] timer;
    logic [15:0] poses[0:3];
    logic [7:0] id,rx_data,servo_error;
    logic rx_valid,rx_framing,packet_done,frame_done,frame_valid;
    logic [15:0] rx_position;
    logic local_rst;
    assign local_rst=rst||abort;
    assign id=8'd1+{6'b0,joint};
    assign busy=state!=IDLE;
    // DRIVE gives external driver a full FPGA clock of setup before packet launch.
    assign bus_tx_en=!local_rst && ((state==DRIVE)||(state==LAUNCH)||(state==WAIT_TX));
    st3215_packet #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD)) packet(
        .clk(clk),.rst(local_rst),.start(state==LAUNCH),.is_read(reading),
        .servo_id(id),.position(poses[joint]),.speed(GOAL_SPEED),
        .tx(bus_tx),.busy(),.done(packet_done));
    uart_rx #(.CLOCK_HZ(CLOCK_HZ),.BAUD(BAUD)) rx_unit(
        .clk(clk),.rst(local_rst||bus_tx_en),.rx_serial(bus_rx),
        .data(rx_data),.data_valid(rx_valid),.framing_error(rx_framing));
    servo_feedback_rx parser(
        .clk(clk),.rst(local_rst),.clear(state!=READ_WAIT),
        .byte_valid(rx_valid),.data(rx_data),.expected_id(id),
        .frame_done(frame_done),.frame_valid(frame_valid),.servo_error(servo_error),.position(rx_position));
    always_ff @(posedge clk)begin
        if(rst)begin
            state<=IDLE;joint<=0;reading<=0;timer<=0;done<=0;
            poses[0]<=0;poses[1]<=0;poses[2]<=0;poses[3]<=0;
            feedback_valid<=0;feedback_error<=0;
            feedback_base<=0;feedback_shoulder<=0;feedback_elbow<=0;feedback_gripper<=0;
        end else if(abort)begin
            state<=IDLE;done<=0;timer<=0; // preserve last diagnostic snapshot
        end else begin
            done<=0;
            case(state)
                IDLE:if(start)begin
                    poses[0]<=base_pos;poses[1]<=shoulder_pos;poses[2]<=elbow_pos;poses[3]<=gripper_pos;
                    reading<=!write_enable;joint<=0;feedback_valid<=0;feedback_error<=0;state<=DRIVE;
                end
                DRIVE:state<=LAUNCH;
                LAUNCH:state<=WAIT_TX;
                WAIT_TX:if(packet_done)begin timer<=0;state<=reading?READ_WAIT:WRITE_GAP;end
                WRITE_GAP:if(timer>=WRITE_GAP_CYCLES-1)state<=NEXT;else timer<=timer+1'b1;
                READ_WAIT:begin
                    if(frame_done)begin
                        if(frame_valid && servo_error==0 && rx_position<=4095)begin
                            feedback_valid[joint]<=1;
                            case(joint)
                                0:feedback_base<=rx_position;
                                1:feedback_shoulder<=rx_position;
                                2:feedback_elbow<=rx_position;
                                3:feedback_gripper<=rx_position;
                            endcase
                        end else feedback_error[joint]<=1;
                        state<=NEXT;
                    end else if(rx_framing || timer>=READ_TIMEOUT_CYCLES-1)begin
                        feedback_error[joint]<=1;state<=NEXT;
                    end else timer<=timer+1'b1;
                end
                NEXT:begin
                    if(joint==3)begin
                        if(reading)begin done<=1;state<=IDLE;end
                        else begin reading<=1;joint<=0;state<=DRIVE;end
                    end else begin joint<=joint+1'b1;state<=DRIVE;end
                end
                default:state<=IDLE;
            endcase
        end
    end
endmodule
