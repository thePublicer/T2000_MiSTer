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
//                             bit 3: LPRINT13 -> PIC1 IR3 (INTR in Mode 1/2),
//                             bit 7: _LPRDATSTB (OBF* in Mode 1/2)
//                   Input  -> bit 6: _LPRACK (ACK* in Mode 1/2)
//    Ctrl   (0x56): Mode set (bit 7=1) or Port C BSR bit set/reset (bit 7=0)
//
//  Group A supports Mode 0 and the output handshake of Modes 1 and 2, which the
//  printer port uses. Nothing on this board can strobe data in, so Mode 1 input
//  and the input half of Mode 2 always show an empty buffer. Group B is Mode 0.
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

    // Group A output handshake: a Port A write drops OBF*, ACK* low raises it again, and INTR is high
    // while OBF*, ACK* and INTE are all high. INTE is set and cleared through the PC6 (output) and PC4
    // (input) bit set/reset commands.
    logic obf_n;
    logic inte_out, inte_in;
    wire  mode2     = ctrl_reg[6];
    wire  mode1     = !ctrl_reg[6] && ctrl_reg[5];
    wire  hs_out    = mode2 || (mode1 && !ctrl_reg[4]);
    wire  hs_in     = mode2 || (mode1 &&  ctrl_reg[4]);
    wire  ack_n     = pc_in[6];
    wire  intr      = hs_out && obf_n && ack_n && inte_out;

    assign pa_out = pa_reg;
    assign pb_out = pb_reg;

    // Port C pins: an upper-half input floats high
    always_comb begin
        pc_out = pc_reg;
        if (ctrl_reg[3])     pc_out[7:4] = 4'hF;
        if (hs_out)          pc_out[7]   = obf_n;
        if (hs_in)           pc_out[5]   = 1'b0;   // IBF
        if (hs_out || hs_in) pc_out[3]   = intr;
    end

    // Port C read: pins, or the status word in the handshake modes
    logic [7:0] pc_rdata;
    always_comb begin
        pc_rdata = {
            ctrl_reg[3] ? pc_in[7:4] : pc_reg[7:4],
            ctrl_reg[0] ? pc_in[3:0] : pc_reg[3:0]
        };
        if (hs_out)          pc_rdata[7:6] = {obf_n, inte_out};
        if (hs_in)           pc_rdata[5:4] = {1'b0, inte_in};
        if (hs_out || hs_in) pc_rdata[3]   = intr;
    end

    // Direction bits from Mode 0 control word:
    //   ctrl_reg[4]: 1=PA input, 0=PA output
    //   ctrl_reg[3]: 1=PC[7:4] input, 0=output
    //   ctrl_reg[1]: 1=PB input, 0=PB output
    //   ctrl_reg[0]: 1=PC[3:0] input, 0=output
    always_comb begin
        case (addr)
            2'd0: rdata = (ctrl_reg[4] || mode2) ? pa_in : pa_reg;
            2'd1: rdata = ctrl_reg[1] ? pb_in : pb_reg;
            2'd2: rdata = pc_rdata;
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
            obf_n    <= 1'b1;
            inte_out <= 1'b0;
            inte_in  <= 1'b0;
        end else begin
            if (!ack_n)
                obf_n <= 1'b1;
            if (cs_wr) case (addr)
                2'd0: begin
                    pa_reg <= wdata;
                    if (hs_out)
                        obf_n <= 1'b0;
                end
                2'd1: pb_reg <= wdata;
                2'd2: pc_reg <= wdata;
                2'd3: begin
                    if (wdata[7]) begin
                        // Mode control word
                        ctrl_reg <= wdata;
                        pa_reg   <= 8'h00;
                        pb_reg   <= 8'h00;
                        pc_reg   <= 8'h00;
                        obf_n    <= 1'b1;
                        inte_out <= 1'b0;
                        inte_in  <= 1'b0;
                    end else begin
                        // Port C bit set/reset (BSR), or interrupt enable in the handshake modes
                        if (hs_out && wdata[3:1] == 3'd6)
                            inte_out <= wdata[0];
                        else if (hs_in && wdata[3:1] == 3'd4)
                            inte_in <= wdata[0];
                        else
                            pc_reg[wdata[3:1]] <= wdata[0];
                    end
                end
            endcase
        end
    end

endmodule
