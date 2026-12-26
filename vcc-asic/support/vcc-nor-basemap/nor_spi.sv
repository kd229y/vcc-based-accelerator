`timescale 1ns/1ps

// Mode-0 SDR SPI. Command/address and writes use IO0. Reads can use IO1
// or four-bit output, with the caller supplying the command and dummy count.
module nor_spi (
    input logic clk, rst, start,
    input logic [7:0] command,
    input logic [23:0] address,
    input logic has_address, quad_read,
    input logic [3:0] dummy_clocks,
    input logic [8:0] tx_count,
    input logic [9:0] rx_count,
    input logic tx_valid,
    input logic [7:0] tx_byte,
    output logic tx_ready,
    output logic rx_valid,
    output logic [7:0] rx_byte,
    output logic busy, done,
    output logic cs_n, sck,
    input logic [3:0] dq_i,
    output logic [3:0] dq_o, dq_oe
);
    typedef enum logic [2:0] {IDLE, HEADER, DUMMY, TX_WAIT, TX, RX, FINISH} state_t;
    state_t state;
    logic [31:0] header;
    logic [5:0] clocks_left;
    logic [8:0] tx_left;
    logic [9:0] rx_left;
    logic [7:0] shift_byte;
    logic [2:0] bit_index;
    logic quad;
    logic [3:0] dummy_latched;
    // Use two FPGA cycles per edge (18.75 MHz at a 75 MHz fabric clock).
    // This leaves margin for the STARTUPE2 clock path and device output delay.
    logic half_tick;

    assign busy = state != IDLE;
    assign tx_ready = state == TX_WAIT;
    always_comb begin
        dq_oe = (busy && !(quad && (state == DUMMY || state == RX || state == FINISH))) ? 4'b1101 : 4'b0000;
        dq_o = {2'b11, 1'b0, state == HEADER ? header[31] : (state == TX && shift_byte[bit_index])};
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            cs_n <= 1;
            sck <= 0;
            done <= 0;
            rx_valid <= 0;
            rx_byte <= 0;
            half_tick <= 0;
        end else begin
            done <= 0;
            rx_valid <= 0;
            if (state == HEADER || state == DUMMY || state == TX || state == RX) half_tick <= !half_tick;
            else half_tick <= 0;
            case (state)
                IDLE: if (start) begin
                    cs_n <= 0;
                    header <= {command, address};
                    clocks_left <= has_address ? 6'd32 : 6'd8;
                    tx_left <= tx_count;
                    rx_left <= rx_count;
                    quad <= quad_read;
                    dummy_latched <= dummy_clocks;
                    bit_index <= 7;
                    state <= HEADER;
                end
                HEADER: if (half_tick) begin
                    sck <= !sck;
                    if (sck) begin
                        header <= header << 1;
                        clocks_left <= clocks_left - 1;
                        if (clocks_left == 1) begin
                            if (dummy_latched != 0) begin
                                clocks_left <= {2'b00, dummy_latched};
                                state <= DUMMY;
                            end else if (tx_left != 0) state <= TX_WAIT;
                            else if (rx_left != 0) state <= RX;
                            else state <= FINISH;
                        end
                    end
                end
                DUMMY: if (half_tick) begin
                    sck <= !sck;
                    if (sck) begin
                        clocks_left <= clocks_left - 1;
                        if (clocks_left == 1) state <= RX;
                    end
                end
                TX_WAIT: if (tx_valid) begin
                    shift_byte <= tx_byte;
                    bit_index <= 7;
                    state <= TX;
                end
                TX: if (half_tick) begin
                    sck <= !sck;
                    if (sck) begin
                        bit_index <= bit_index - 1;
                        if (bit_index == 0) begin
                            tx_left <= tx_left - 1;
                            state <= tx_left == 1 ? FINISH : TX_WAIT;
                        end
                    end
                end
                RX: if (half_tick) begin
                    sck <= !sck;
                    if (!sck) begin
                        if (quad) shift_byte <= {shift_byte[3:0], dq_i};
                        else shift_byte <= {shift_byte[6:0], dq_i[1]};
                    end else if (bit_index == (quad ? 3 : 0)) begin
                        rx_valid <= 1;
                        rx_byte <= shift_byte;
                        rx_left <= rx_left - 1;
                        bit_index <= 7;
                        if (rx_left == 1) state <= FINISH;
                    end else bit_index <= bit_index - (quad ? 3'd4 : 3'd1);
                end
                FINISH: begin
                    cs_n <= 1;
                    done <= 1;
                    state <= IDLE;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
