// Winbond ShareToNYCU, slide 4. Behavioral model for simulation.
`timescale 1ns/1ps

module mem_array_model_burst #(
    parameter integer ADDR_W = 19,
    parameter integer DATA_W = 256,
    parameter integer DEPTH  = (1 << ADDR_W),

    parameter integer BURST_MAX = 16,
    parameter integer BURST_LEN_W = 8,

    parameter integer READ_LATENCY_NS = 300,
    parameter integer BURST_WORD_INTERVAL_NS = 5,
    parameter integer PROGRAM_LATENCY_NS = 20000,
    parameter integer VALID_PULSE_NS = 1,
    parameter integer INIT_MEM = 1
) (
    input  wire                        rst_n,

    input  wire                        rd_en,
    input  wire                        wr_en,

    input  wire                        burst_en,
    input  wire [BURST_LEN_W-1:0]      burst_len,

    input  wire [ADDR_W-1:0]           addr,
    input  wire [DATA_W-1:0]           wr_data,

    // Word 0 is stored in the least-significant DATA_W bits.
    input  wire [DATA_W*BURST_MAX-1:0] wr_burst_data,

    output reg  [DATA_W-1:0]           rd_data,
    output reg                         rd_valid,
    output reg                         rd_last,
    output reg                         rd_busy,

    output reg                         wr_done,
    output reg                         wr_busy
);

    reg [DATA_W-1:0] mem [0:DEPTH-1];

    integer i;

    initial begin
        rd_data  = {DATA_W{1'b0}};
        rd_valid = 1'b0;
        rd_last  = 1'b0;
        rd_busy  = 1'b0;

        wr_done  = 1'b0;
        wr_busy  = 1'b0;

        if (INIT_MEM != 0) begin
            for (i = 0; i < DEPTH; i = i + 1)
                mem[i] = {DATA_W{1'b0}};
        end
    end

    // Burst read:
    // rd_en rising edge
    //     -> READ_LATENCY_NS
    //     -> rd_valid for each returned word
    //     -> rd_last asserted with the final word
    always @(posedge rd_en or negedge rst_n) begin : read_transaction
        integer j;
        integer mem_index;
        integer read_words;
        reg [ADDR_W-1:0] addr_q;

        if (!rst_n) begin
            rd_data  <= {DATA_W{1'b0}};
            rd_valid <= 1'b0;
            rd_last  <= 1'b0;
            rd_busy  <= 1'b0;
        end
        else if (!rd_busy) begin
            // Capture request-time values.
            addr_q = addr;

            if (!burst_en || (burst_len == 0))
                read_words = 1;
            else if (burst_len > BURST_MAX)
                read_words = BURST_MAX;
            else
                read_words = burst_len;

            rd_busy <= 1'b1;

            #READ_LATENCY_NS;

            for (j = 0; j < read_words; j = j + 1) begin
                mem_index = addr_q + j;

                if (mem_index < DEPTH)
                    rd_data <= mem[mem_index];
                else
                    rd_data <= {DATA_W{1'b0}};

                rd_valid <= 1'b1;
                rd_last  <= (j == read_words - 1);

                #VALID_PULSE_NS;

                rd_valid <= 1'b0;
                rd_last  <= 1'b0;

                if ((j < read_words - 1) &&
                    (BURST_WORD_INTERVAL_NS > VALID_PULSE_NS)) begin
                    #(BURST_WORD_INTERVAL_NS - VALID_PULSE_NS);
                end
            end

            rd_busy <= 1'b0;
        end
    end

    // Burst write:
    // wr_en rising edge
    //     -> PROGRAM_LATENCY_NS
    //     -> complete burst is committed
    //     -> wr_done pulse
    always @(posedge wr_en or negedge rst_n) begin : write_transaction
        integer j;
        integer mem_index;
        integer write_words;

        reg [ADDR_W-1:0] addr_q;
        reg [DATA_W-1:0] wr_data_q;
        reg [DATA_W*BURST_MAX-1:0] burst_data_q;
        reg single_word_q;

        if (!rst_n) begin
            wr_done <= 1'b0;
            wr_busy <= 1'b0;
        end
        else if (!wr_busy) begin
            // Capture request-time values.
            addr_q        = addr;
            wr_data_q     = wr_data;
            burst_data_q  = wr_burst_data;
            single_word_q = (!burst_en || (burst_len == 0));

            if (single_word_q)
                write_words = 1;
            else if (burst_len > BURST_MAX)
                write_words = BURST_MAX;
            else
                write_words = burst_len;

            wr_busy <= 1'b1;

            #PROGRAM_LATENCY_NS;

            for (j = 0; j < write_words; j = j + 1) begin
                mem_index = addr_q + j;

                if (mem_index < DEPTH) begin
                    if (single_word_q)
                        mem[mem_index] <= wr_data_q;
                    else
                        mem[mem_index] <=
                            burst_data_q[j*DATA_W +: DATA_W];
                end
            end

            wr_done <= 1'b1;

            #VALID_PULSE_NS;

            wr_done <= 1'b0;
            wr_busy <= 1'b0;
        end
    end

endmodule

