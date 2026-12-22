// AI-assisted update: Q9.7 joint angle to encoder counts. Uncalibrated defaults.
module servo_position_map #(
    parameter int CENTER=2048,DIRECTION=1,MIN_POS=0,MAX_POS=4095
)(
    input logic signed [15:0] angle_q7,
    output logic [15:0] position
);
    logic signed [63:0] candidate;
    always_comb begin
        candidate=64'(CENTER)+($signed(angle_q7)*64'sd4096*DIRECTION)/64'sd46080;
        if(candidate<64'(MIN_POS))position=MIN_POS[15:0];
        else if(candidate>64'(MAX_POS))position=MAX_POS[15:0];
        else position=candidate[15:0];
    end
endmodule
