// AI-assisted extension: synchronized, speed-limited joint-space interpolation.
// Digital differential analyzer (DDA): no variable division; repeated subtract
// distributes each joint's signed Q7 delta across a common number of ticks.
module trajectory_planner #(
    parameter int STEP_Q7=128
)(
    input logic clk,rst,start,tick,
    input logic signed [15:0] target_base,target_shoulder,target_elbow,
    output logic signed [15:0] current_base,current_shoulder,current_elbow,
    output logic moving,done,update_busy
);
    logic signed [16:0] rb,rs,re;
    logic [16:0] ab,as_,ae,maxdelta,req_steps,steps,index;
    logic [16:0] mag_b,mag_s,mag_e;
    logic neg_b,neg_s,neg_e;
    logic [17:0] acc_b,acc_s,acc_e;
    logic signed [15:0] work_b,work_s,work_e;
    function automatic logic [16:0] magnitude(input logic signed [16:0] v);
        magnitude=(v<0)?$unsigned(-v):$unsigned(v);
    endfunction
    always_comb begin
        rb=$signed(target_base)-$signed(current_base);
        rs=$signed(target_shoulder)-$signed(current_shoulder);
        re=$signed(target_elbow)-$signed(current_elbow);
        ab=magnitude(rb);as_=magnitude(rs);ae=magnitude(re);
        maxdelta=(ab>as_)?ab:as_; if(ae>maxdelta)maxdelta=ae;
        req_steps=17'((32'(maxdelta)+STEP_Q7-1)/STEP_Q7); // parameter divisor
    end
    always_ff @(posedge clk) begin
        if(rst)begin
            current_base<=0;current_shoulder<=0;current_elbow<=0;
            work_b<=0;work_s<=0;work_e<=0;steps<=0;index<=0;
            mag_b<=0;mag_s<=0;mag_e<=0;neg_b<=0;neg_s<=0;neg_e<=0;
            acc_b<=0;acc_s<=0;acc_e<=0;moving<=0;done<=0;update_busy<=0;
        end else begin
            done<=0;
            if(start)begin
                mag_b<=ab;mag_s<=as_;mag_e<=ae;neg_b<=rb<0;neg_s<=rs<0;neg_e<=re<0;
                steps<=req_steps;index<=0;acc_b<=0;acc_s<=0;acc_e<=0;update_busy<=0;
                moving<=req_steps!=0;if(req_steps==0)done<=1;
            end else if(update_busy)begin
                if(acc_b>={1'b0,steps} || acc_s>={1'b0,steps} || acc_e>={1'b0,steps})begin
                    if(acc_b>={1'b0,steps})begin acc_b<=acc_b-{1'b0,steps};work_b<=neg_b?work_b-16'sd1:work_b+16'sd1;end
                    if(acc_s>={1'b0,steps})begin acc_s<=acc_s-{1'b0,steps};work_s<=neg_s?work_s-16'sd1:work_s+16'sd1;end
                    if(acc_e>={1'b0,steps})begin acc_e<=acc_e-{1'b0,steps};work_e<=neg_e?work_e-16'sd1:work_e+16'sd1;end
                end else begin
                    current_base<=work_b;current_shoulder<=work_s;current_elbow<=work_e;
                    update_busy<=0;index<=index+1'b1;
                    if(index+1'b1>=steps)begin moving<=0;done<=1;end
                end
            end else if(tick&&moving)begin
                acc_b<=acc_b+mag_b;acc_s<=acc_s+mag_s;acc_e<=acc_e+mag_e;
                work_b<=current_base;work_s<=current_shoulder;work_e<=current_elbow;
                update_busy<=1;
            end
        end
    end
endmodule
