// AI-assisted extension: general positive-elbow IK, not a preset table.
// Coordinates: mm relative to shoulder pivot; +z up. Q9.7 degrees outputs.
// Model: radial base yaw and planar links; no tool offset or collision model.
module ik_3d #(
    parameter integer L1_MM=130, L2_MM=120
)(
    input logic clk,rst,start,
    input logic signed [15:0] x_mm,y_mm,z_mm,
    output logic busy,done,valid,
    output logic signed [15:0] base_q7,shoulder_q7,elbow_q7
);
    localparam logic signed [63:0] A=64'(L1_MM),B=64'(L2_MM);
    localparam logic signed [63:0] DEN=2*A*B, MAX2=(A+B)*(A+B), MIN2=(A-B)*(A-B);
    typedef enum logic [3:0] {IDLE,GEOMETRY,R_START,R_WAIT,S_START,S_WAIT,
        BASE_START,BASE_WAIT,E_START,E_WAIT,T_START,T_WAIT,O_START,O_WAIT} state_t;
    state_t state;
    logic signed [63:0] x,y,z,r2,d2,num,disc;
    logic signed [63:0] cnum;
    logic [31:0] radial_q8,sine_q8;
    logic [63:0] sqrt_in;
    logic [31:0] sqrt_out;
    logic sqrt_start,sqrt_done;
    logic atan_start,atan_done,atan_valid;
    logic signed [63:0] ax,ay;
    logic signed [15:0] angle,tilt_q7;
    logic signed [16:0] shoulder_difference;
    assign busy=(state!=IDLE);
    always_comb begin
        r2=x*x+y*y;
        d2=r2+z*z;
        num=d2-A*A-B*B;
        disc=DEN*DEN-cnum*cnum;
        sqrt_start=(state==R_START)||(state==S_START);
        sqrt_in=(state==R_START)?($unsigned(r2)<<16):($unsigned(disc)<<16);
        atan_start=(state==BASE_START)||(state==E_START)||(state==T_START)||(state==O_START);
        ax=1; ay=0;
        case(state)
            BASE_START: begin ax=x; ay=y; end
            E_START: begin ax=cnum<<<8; ay=$signed({32'b0,sine_q8}); end
            T_START: begin ax=$signed({32'b0,radial_q8}); ay=z<<<8; end
            O_START: begin ax=(A*DEN+B*cnum)<<<8; ay=B*$signed({32'b0,sine_q8}); end
            default: begin end
        endcase
        shoulder_difference=$signed(tilt_q7)-$signed(angle);
    end
    isqrt64 sqrt_unit(.clk(clk),.rst(rst),.start(sqrt_start),.radicand(sqrt_in),
        .busy(),.done(sqrt_done),.root(sqrt_out));
    cordic_atan2 angle_unit(.clk(clk),.rst(rst),.start(atan_start),.x(ax),.y(ay),
        .busy(),.done(atan_done),.valid(atan_valid),.angle_q7(angle));
    always_ff @(posedge clk) begin
        if(rst) begin
            state<=IDLE; x<=0; y<=0; z<=0; cnum<=0; radial_q8<=0; sine_q8<=0;
            base_q7<=0; shoulder_q7<=0; elbow_q7<=0; tilt_q7<=0; done<=0; valid<=0;
        end else begin
            done<=0;
            case(state)
                IDLE: if(start) begin
                    x<={{48{x_mm[15]}},x_mm}; y<={{48{y_mm[15]}},y_mm}; z<={{48{z_mm[15]}},z_mm};
                    valid<=0; state<=GEOMETRY;
                end
                GEOMETRY: begin
                    // r=0 leaves yaw undefined; reject. Equal-length folded pose also rejected.
                    if(r2==0 || d2<MIN2 || d2>MAX2) begin done<=1; valid<=0; state<=IDLE; end
                    else begin cnum<=num; state<=R_START; end
                end
                R_START: state<=R_WAIT;
                R_WAIT: if(sqrt_done) begin radial_q8<=sqrt_out; state<=S_START; end
                S_START: state<=S_WAIT;
                S_WAIT: if(sqrt_done) begin sine_q8<=sqrt_out; state<=BASE_START; end
                BASE_START: state<=BASE_WAIT;
                BASE_WAIT: if(atan_done) begin base_q7<=angle; state<=E_START; end
                E_START: state<=E_WAIT;
                E_WAIT: if(atan_done) begin elbow_q7<=angle; state<=T_START; end
                T_START: state<=T_WAIT;
                T_WAIT: if(atan_done) begin tilt_q7<=angle; state<=O_START; end
                O_START: state<=O_WAIT;
                O_WAIT: if(atan_done) begin
                    if(atan_valid && shoulder_difference>=-17'sd32768 && shoulder_difference<=17'sd32767) begin
                        shoulder_q7<=shoulder_difference[15:0]; valid<=1;
                    end else valid<=0;
                    done<=1; state<=IDLE;
                end
                default:state<=IDLE;
            endcase
        end
    end
endmodule
