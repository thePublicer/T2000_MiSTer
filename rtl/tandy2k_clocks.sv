//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Clock Enable Generator (from 56.000 MHz clk_sys)
//
//  Exact integer divisions of 56.000 MHz:
//    - ce_8m : 56 MHz / 7  = 8.000 MHz (80186 CPU clock & PCB timer base/4 = 2 MHz)
//    - ce_2m : 56 MHz / 28 = 2.000 MHz (8253 PIT Ch1 baud clock & Ch2 refresh)
//    - ce_1m : 56 MHz / 56 = 1.000 MHz (8253 PIT Ch0 speaker clock)
//============================================================================

`default_nettype none

module tandy2k_clocks (
    input  logic clk_sys,       // 56.000 MHz
    input  logic reset,
    output logic ce_8m,
    output logic ce_2m,
    output logic ce_1m
);

    logic [2:0] div7;
    logic [2:0] div8;

    always_ff @(posedge clk_sys or posedge reset) begin
        if (reset) begin
            div7  <= 3'd0;
            div8  <= 3'd0;
            ce_8m <= 1'b0;
            ce_2m <= 1'b0;
            ce_1m <= 1'b0;
        end else begin
            if (div7 == 3'd6) begin
                div7  <= 3'd0;
                ce_8m <= 1'b1;
                div8  <= div8 + 3'd1;
                ce_2m <= (div8[1:0] == 2'b11);
                ce_1m <= (div8 == 3'b111);
            end else begin
                div7  <= div7 + 3'd1;
                ce_8m <= 1'b0;
                ce_2m <= 1'b0;
                ce_1m <= 1'b0;
            end
        end
    end

endmodule
