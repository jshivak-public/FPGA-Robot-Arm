// AI-assisted extension: rounded baud divider for host UART; original structure retained.
// AI-assisted starter module: cite this assistance in the ECE 385 report.
// 8-N-1 UART transmitter. 'start' is accepted only while busy==0.
module uart_tx #(
    parameter int CLOCK_HZ = 100_000_000,
    parameter int BAUD = 1_000_000
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       start,
    input  logic [7:0] data,
    output logic       tx,
    output logic       busy,
    output logic       done
);
    localparam int CLKS_PER_BIT = (CLOCK_HZ + BAUD/2) / BAUD;
    localparam int COUNT_WIDTH = (CLKS_PER_BIT > 1) ? $clog2(CLKS_PER_BIT) : 1;

    typedef enum logic [1:0] {IDLE, START_BIT, DATA_BITS, STOP_BIT} state_t;
    state_t state;
    logic [COUNT_WIDTH-1:0] count;
    logic [7:0] shift_data;
    logic [2:0] bit_index;

    assign busy = (state != IDLE);

    initial begin
        assert(CLOCK_HZ >= 4*BAUD)
            else $error("UART requires at least four clock cycles per bit");
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= IDLE;
            tx         <= 1'b1;
            count      <= '0;
            shift_data <= '0;
            bit_index  <= '0;
            done       <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state)
                IDLE: begin
                    tx <= 1'b1;
                    count <= '0;
                    if (start) begin
                        shift_data <= data;
                        bit_index  <= '0;
                        tx         <= 1'b0;
                        state      <= START_BIT;
                    end
                end
                START_BIT: begin
                    if (count == COUNT_WIDTH'(CLKS_PER_BIT-1)) begin
                        count <= '0;
                        tx <= shift_data[0];
                        state <= DATA_BITS;
                    end else count <= count + 1'b1;
                end
                DATA_BITS: begin
                    if (count == COUNT_WIDTH'(CLKS_PER_BIT-1)) begin
                        count <= '0;
                        shift_data <= {1'b0, shift_data[7:1]};
                        if (bit_index == 3'd7) begin
                            tx <= 1'b1;
                            state <= STOP_BIT;
                        end else begin
                            tx <= shift_data[1];
                            bit_index <= bit_index + 1'b1;
                        end
                    end else count <= count + 1'b1;
                end
                STOP_BIT: begin
                    if (count == COUNT_WIDTH'(CLKS_PER_BIT-1)) begin
                        count <= '0;
                        tx <= 1'b1;
                        done <= 1'b1;
                        state <= IDLE;
                    end else count <= count + 1'b1;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
