// AI-assisted extension: ST-series 2-data-byte status packet parser.
// FF FF ID 04 ERROR POS_LO POS_HI CHECKSUM; reset/clear between transactions.
module servo_feedback_rx(
    input logic clk,rst,clear,byte_valid,
    input logic [7:0] data,expected_id,
    output logic frame_done,frame_valid,
    output logic [7:0] servo_error,
    output logic [15:0] position
);
    typedef enum logic [2:0]{H0,H1,ID,LEN,ERR,LO,HI,CK} state_t;
    state_t state;
    logic [7:0] sum,low,high,error_byte;
    logic id_ok;
    always_ff @(posedge clk)begin
        if(rst||clear)begin
            state<=H0;sum<=0;low<=0;high<=0;error_byte<=0;id_ok<=0;
            frame_done<=0;frame_valid<=0;servo_error<=0;position<=0;
        end else begin
            frame_done<=0;frame_valid<=0;
            if(byte_valid)begin
                case(state)
                    H0:if(data==8'hff)state<=H1;
                    H1:if(data==8'hff)state<=ID;else state<=H0;
                    ID:begin
                        if(data!=8'hff)begin sum<=data;id_ok<=(data==expected_id);state<=LEN;end
                    end
                    LEN:if(data==8'h04)begin sum<=sum+data;state<=ERR;end else state<=H0;
                    ERR:begin error_byte<=data;sum<=sum+data;state<=LO;end
                    LO:begin low<=data;sum<=sum+data;state<=HI;end
                    HI:begin high<=data;sum<=sum+data;state<=CK;end
                    CK:begin
                        frame_done<=1;
                        frame_valid<=id_ok&&(data==~sum);
                        position<={high,low};servo_error<=error_byte;state<=H0;
                    end
                    default:state<=H0;
                endcase
            end
        end
    end
endmodule
