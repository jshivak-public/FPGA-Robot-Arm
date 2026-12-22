// AI-assisted extension: vectoring CORDIC, 18 iterations.
// Inputs are signed integers with a common scale; output degrees Q9.7.
module cordic_atan2 (
    input logic clk,rst,start,
    input logic signed [63:0] x,y,
    output logic busy,done,valid,
    output logic signed [15:0] angle_q7
);
    logic signed [63:0] vx,vy,nx,ny;
    logic signed [31:0] phase,nphase;
    logic [4:0] iteration;
    function automatic logic signed [31:0] atan_lut(input logic [4:0] i);
        case(i)
            5'd0: atan_lut = 32'sd2949120;
            5'd1: atan_lut = 32'sd1740967;
            5'd2: atan_lut = 32'sd919879;
            5'd3: atan_lut = 32'sd466945;
            5'd4: atan_lut = 32'sd234379;
            5'd5: atan_lut = 32'sd117304;
            5'd6: atan_lut = 32'sd58666;
            5'd7: atan_lut = 32'sd29335;
            5'd8: atan_lut = 32'sd14668;
            5'd9: atan_lut = 32'sd7334;
            5'd10: atan_lut = 32'sd3667;
            5'd11: atan_lut = 32'sd1833;
            5'd12: atan_lut = 32'sd917;
            5'd13: atan_lut = 32'sd458;
            5'd14: atan_lut = 32'sd229;
            5'd15: atan_lut = 32'sd115;
            5'd16: atan_lut = 32'sd57;
            5'd17: atan_lut = 32'sd29;
            default: atan_lut=0;
        endcase
    endfunction
    function automatic logic signed [15:0] q7(input logic signed [31:0] a);
        logic signed [31:0] rounded;
        begin
            if(a<0) rounded=-(((-a)+32'sd256)>>>9);
            else rounded=(a+32'sd256)>>>9;
            q7=rounded[15:0];
        end
    endfunction
    always_comb begin
        nx=vx; ny=vy; nphase=phase;
        if(vy>0) begin
            nx=vx+(vy>>>iteration); ny=vy-(vx>>>iteration);
            nphase=phase+atan_lut(iteration);
        end else if(vy<0) begin
            nx=vx-(vy>>>iteration); ny=vy+(vx>>>iteration);
            nphase=phase-atan_lut(iteration);
        end
    end
    always_ff @(posedge clk) begin
        if(rst) begin
            vx<=0; vy<=0; phase<=0; iteration<=0;
            busy<=0; done<=0; valid<=0; angle_q7<=0;
        end else begin
            done<=0;
            if(!busy && start) begin
                valid<=1;
                if(x==0 && y==0) begin valid<=0; angle_q7<=0; done<=1; end
                else if(x==0) begin angle_q7<=(y>0)?16'sd11520:-16'sd11520; done<=1; end
                else if(y==0) begin angle_q7<=(x>0)?16'sd0:16'sd23040; done<=1; end
                else begin
                    // IK inputs are bounded below 2^40. Extra fractional precision.
                    vx<=(x<0)?((-x)<<<16):(x<<<16);
                    vy<=(x<0)?((-y)<<<16):(y<<<16);
                    phase<=(x<0)?((y>=0)?32'sd11796480:-32'sd11796480):32'sd0;
                    iteration<=0; busy<=1;
                end
            end else if(busy) begin
                vx<=nx; vy<=ny; phase<=nphase;
                if(iteration==17) begin angle_q7<=q7(nphase); busy<=0; done<=1; end
                else iteration<=iteration+1'b1;
            end
        end
    end
endmodule
