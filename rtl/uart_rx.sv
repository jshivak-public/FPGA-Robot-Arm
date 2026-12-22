// AI-assisted extension: rounded baud divider for host UART; original structure retained.
// AI-generated next-stage UART receiver. NOT yet run in Vivado XSIM.
// 8 data bits, no parity, one stop bit. Emits a one-clock data_valid pulse.
// This receives asynchronous logic-level UART, NOT the ST3215 half-duplex
// electrical bus directly (external level shifting/direction control needed).
module uart_rx #(
    parameter int CLOCK_HZ = 100_000_000,
    parameter int BAUD = 1_000_000
) (
    input  logic clk, rst, rx_serial,
    output logic [7:0] data,
    output logic       data_valid,
    output logic       framing_error
);
    localparam int CLKS_PER_BIT = (CLOCK_HZ + BAUD/2) / BAUD;
    localparam int COUNT_W = (CLKS_PER_BIT > 1) ? $clog2(CLKS_PER_BIT) : 1;
    typedef enum logic [1:0] {IDLE, START, DATA_BITS, STOP} state_t;
    state_t state;
    logic rx_meta, rx_sync;
    logic [COUNT_W-1:0] count;
    logic [2:0] bit_index;
    logic [7:0] shift;

    always_ff @(posedge clk) begin
        rx_meta <= rx_serial;
        rx_sync <= rx_meta;
        if (rst) begin
            state <= IDLE;
            count <= '0;
            bit_index <= '0;
            shift <= '0;
            data <= '0;
            data_valid <= 1'b0;
            framing_error <= 1'b0;
        end else begin
            data_valid <= 1'b0;
            framing_error <= 1'b0;
            case (state)
                IDLE: if (!rx_sync) begin
                    count <= COUNT_W'(CLKS_PER_BIT / 2 - 1);
                    state <= START;
                end
                START: if (count != 0) count <= count - 1'b1;
                else if (!rx_sync) begin
                    count <= COUNT_W'(CLKS_PER_BIT - 1);
                    bit_index <= 0;
                    state <= DATA_BITS;
                end else state <= IDLE;
                DATA_BITS: if (count != 0) count <= count - 1'b1;
                else begin
                    shift[bit_index] <= rx_sync;
                    count <= COUNT_W'(CLKS_PER_BIT - 1);
                    if (bit_index == 7) state <= STOP;
                    else bit_index <= bit_index + 1'b1;
                end
                STOP: if (count != 0) count <= count - 1'b1;
                else begin
                    if (rx_sync) begin
                        data <= shift;
                        data_valid <= 1'b1;
                    end else framing_error <= 1'b1;
                    state <= IDLE;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
