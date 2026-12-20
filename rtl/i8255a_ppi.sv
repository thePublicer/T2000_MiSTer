//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Intel 8255A Programmable Peripheral Interface (PPI)
//
//  I/O 0x0050-0x0057 (even bytes: A[2:1] = 0..3):
//    Port A (0x50): Output -> Centronics printer data latch
//    Port B (0x52): Input  -> Muxed by PC[2:1]:
//                     00 (LPINEN):   Printer status (ACK/FLT/SEL/PE/BUSY)
//                     01 (KBDINEN):  Keyboard scancode (read also clears KBD IRQ)
//                     10 (PORTINEN): PCB revision (0x03)
//    Port C (0x54): Output -> bit 0: PA dir, bits [2:1]: PB mux select,
//                             bit 3: LPRINT13 -> PIC1 IR3,
//                             bit 7: _LPRDATSTB
//                   Input  -> bit 6: _LPRACK
//    Ctrl   (0x56): Mode set (bit 7=1) or Port C BSR bit set/reset (bit 7=0)
//============================================================================

`default_nettype none

module i8255a_ppi (
    input  logic       clk,
    input  logic       reset,

    // Host register bus (1-clk strobes)
    input  logic       cs_rd,
    input  logic       cs_wr,
    input  logic [1:0] addr,        // 0=PA, 1=PB, 2=PC, 3=Control
    input  logic [7:0] wdata,
    output logic [7:0] rdata,

    // Parallel port pins
    output logic [7:0] pa_out,
    input  logic [7:0] pa_in,
    input  logic [7:0] pb_in,
    output logic [7:0] pb_out,
    output logic [7:0] pc_out,
    input  logic [7:0] pc_in
);

    logic [7:0] pa_reg;
    logic [7:0] pb_reg;
    logic [7:0] pc_reg;
    logic [7:0] ctrl_reg;

    assign pa_out = pa_reg;
    assign pb_out = pb_reg;
    assign pc_out = pc_reg;

    // Direction bits from Mode 0 control word:
    //   ctrl_reg[4]: 1=PA input, 0=PA output
    //   ctrl_reg[3]: 1=PC[7:4] input, 0=output
    //   ctrl_reg[1]: 1=PB input, 0=PB output
    //   ctrl_reg[0]: 1=PC[3:0] input, 0=output
    always_comb begin
        case (addr)
            2'd0: rdata = ctrl_reg[4] ? pa_in : pa_reg;
            2'd1: rdata = ctrl_reg[1] ? pb_in : pb_reg;
            2'd2: rdata = {
                ctrl_reg[3] ? pc_in[7:4] : pc_reg[7:4],
                ctrl_reg[0] ? pc_in[3:0] : pc_reg[3:0]
            };
            2'd3: rdata = ctrl_reg;
        endcase
    end

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_rd;
    assign unused_rd = cs_rd;
    /* verilator lint_on UNUSEDSIGNAL */

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            pa_reg   <= 8'h00;
            pb_reg   <= 8'h00;
            pc_reg   <= 8'h00;
            ctrl_reg <= 8'h9B; // All inputs on reset (standard 8255A default)
        end else if (cs_wr) begin
            case (addr)
                2'd0: pa_reg <= wdata;
                2'd1: pb_reg <= wdata;
                2'd2: pc_reg <= wdata;
                2'd3: begin
                    if (wdata[7]) begin
                        // Mode control word
                        ctrl_reg <= wdata;
                        pa_reg   <= 8'h00;
                        pb_reg   <= 8'h00;
                        pc_reg   <= 8'h00;
                    end else begin
                        // Port C bit set/reset (BSR)
                        pc_reg[wdata[3:1]] <= wdata[0];
                    end
                end
            endcase
        end
    end

endmodule
