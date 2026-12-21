//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Printer port strobe one-shot + always-ready virtual Centronics printer
//
//  The board turns the falling edge of 8255A PC7 (OBF* in Mode 1) into a
//  ~1.5 us strobe with a 74LS123 (U24). The virtual printer accepts the byte
//  at the end of the strobe, stays busy for ~50 us and then acknowledges it
//  with a ~5 us low pulse on ACK*.
//============================================================================

`default_nettype none

module tandy2k_printer #(
    parameter int STROBE_CLKS = 84,     // 1.5 us @ 56.000 MHz
    parameter int BUSY_CLKS   = 2800,   // 50 us, including the ACK* pulse
    parameter int ACK_CLKS    = 280     // 5 us
) (
    input  logic       clk,
    input  logic       reset,

    input  logic       pc7,             // 8255A PC7: strobe on the falling edge
    input  logic [7:0] data,            // Printer data lines

    output logic       ack_n,
    output logic       busy,

    output logic       out_valid,       // 1-clk pulse: out_data holds an accepted byte
    output logic [7:0] out_data
);

    logic        pc7_prev;
    logic [6:0]  strobe_cnt;
    logic [11:0] busy_cnt;

    assign busy  = (strobe_cnt != 7'd0) || (busy_cnt != 12'd0);
    assign ack_n = !((busy_cnt != 12'd0) && (busy_cnt <= 12'(ACK_CLKS)));

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            pc7_prev   <= 1'b1;
            strobe_cnt <= 7'd0;
            busy_cnt   <= 12'd0;
            out_valid  <= 1'b0;
            out_data   <= 8'h00;
        end else begin
            pc7_prev  <= pc7;
            out_valid <= 1'b0;

            if (busy_cnt != 12'd0)
                busy_cnt <= busy_cnt - 12'd1;

            if (strobe_cnt != 7'd0) begin
                strobe_cnt <= strobe_cnt - 7'd1;
                if (strobe_cnt == 7'd1) begin
                    out_valid <= 1'b1;
                    out_data  <= data;
                    busy_cnt  <= 12'(BUSY_CLKS);
                end
            end else if (pc7_prev && !pc7 && !busy) begin
                strobe_cnt <= 7'(STROBE_CLKS);
            end
        end
    end

endmodule
