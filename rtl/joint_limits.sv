// AI-assisted update: Q9.7 degrees supports the entire 0..150 degree elbow range.
module joint_limits #(
    parameter int BASE_MIN=-90,BASE_MAX=90,SHOULDER_MIN=-60,SHOULDER_MAX=90,ELBOW_MIN=0,ELBOW_MAX=150
)(
    input logic ik_valid,
    input logic signed [15:0] base_q7,shoulder_q7,elbow_q7,
    output logic valid
);
    always_comb valid=ik_valid &&
        (int'($signed(base_q7))>=BASE_MIN*128)&&(int'($signed(base_q7))<=BASE_MAX*128)&&
        (int'($signed(shoulder_q7))>=SHOULDER_MIN*128)&&(int'($signed(shoulder_q7))<=SHOULDER_MAX*128)&&
        (int'($signed(elbow_q7))>=ELBOW_MIN*128)&&(int'($signed(elbow_q7))<=ELBOW_MAX*128);
endmodule
