//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Intel 8259A Programmable Interrupt Controller (PIC)
//
//  Used in dual-slave cascade configuration with the 80186 internal PIC:
//    PIC0 (I/O 0x0060-0x0063, A0 = addr[1]): INT0 -> 80186 INT0
//      IR0: MEMINT00, IR1: TMOINT01, IR2: SERINT02, IR3: BUSINT03,
//      IR4: FLDINT04, IR5: BUSINT05, IR6: HDCINT06, IR7: BUSINT07
//    PIC1 (I/O 0x0070-0x0073, A0 = addr[1]): INT1 -> 80186 INT1
//      IR0: KBDINT10, IR1: VIDINT11, IR2: RATINT12, IR3: LPRINT13,
//      IR4: MCPINT14, IR5: MEMINT15, IR6: DMEINT16, IR7: BUSINT17
//============================================================================

`default_nettype none

module i8259a (
    input  logic       clk,
    input  logic       reset,

    // Host register bus (1-clk strobes)
    input  logic       cs_rd,
    input  logic       cs_wr,
    input  logic       a0,          // 0 = A0=0 (ICW1/OCW2/OCW3), 1 = A0=1 (ICW2-4/OCW1)
    input  logic [7:0] wdata,
    output logic [7:0] rdata,

    // Interrupt request lines (active high)
    input  logic [7:0] ir,

    // Master interrupt interface (to 80186 PCB INT0/INT1)
    output logic       int_out,
    output logic [7:0] vec_out,
    input  logic       inta         // 1-clk acknowledge pulse from 80186 PCB
);

    // Initialization state machine
    typedef enum logic [1:0] {
        INIT_DONE = 2'd0,
        INIT_ICW2 = 2'd1,
        INIT_ICW3 = 2'd2,
        INIT_ICW4 = 2'd3
    } init_state_t;

    init_state_t init_state;

    logic       icw4_needed;
    logic       single_mode;
    logic       level_trig;
    logic       auto_eoi;
    logic [4:0] vec_base;       // ICW2[7:3]
    logic [7:0] icw3;

    logic [7:0] irr;            // Interrupt Request Register
    logic [7:0] isr;            // In-Service Register
    logic [7:0] imr;            // Interrupt Mask Register
    logic [7:0] ir_prev;

    logic [2:0] prio_base;      // Lowest-priority base (default 0 -> IR0 highest)
    logic       read_isr;       // OCW3 RR/RIS: 0=IRR, 1=ISR
    logic       poll_mode;      // OCW3 P bit
    logic       sfnm;           // ICW4 SFNM

    // Priority resolver: highest-priority unmasked request that is strictly higher priority than any
    // active ISR bit. Returns {found, level}.
    function automatic logic [3:0] resolve(input logic [7:0] req);
        logic       found;
        logic       blocked;
        logic [2:0] sel;
        logic [2:0] idx;

        found   = 1'b0;
        blocked = 1'b0;
        sel     = 3'd7;

        for (int i = 0; i < 8; i++) begin
            idx = prio_base + 3'(i);
            if (!found && !blocked) begin
                if (isr[idx] && !sfnm) begin
                    blocked = 1'b1;
                end else if (req[idx] && !imr[idx]) begin
                    found = 1'b1;
                    sel   = idx;
                end else if (isr[idx] && sfnm) begin
                    blocked = 1'b1;
                end
            end
        end
        return {found, sel};
    endfunction

    logic       pending;
    logic [2:0] best_ir;
    logic [7:0] best_mask;

    always_comb begin
        {pending, best_ir} = resolve(irr);
        best_mask = pending ? (8'h01 << best_ir) : 8'h00;
    end

    // An IR input must stay high until INTA. If every request has gone by then (a short pulse such as
    // TMOINT01), the 8259A answers with a default IR7 and sets no ISR bit.
    logic       live_found;
    logic [2:0] live_ir;
    always_comb {live_found, live_ir} = resolve(irr & ir);

    assign int_out = pending && (init_state == INIT_DONE);
    assign vec_out = {vec_base, live_found ? live_ir : 3'd7};

    // Combinational readback
    always_comb begin
        if (poll_mode) begin
            rdata = {pending, 4'b0000, best_ir};
        end else if (a0) begin
            rdata = imr;
        end else begin
            rdata = read_isr ? isr : irr;
        end
    end

    // Find highest-priority active ISR bit for non-specific EOI
    logic [7:0] highest_isr_mask;
    logic [2:0] highest_isr_idx;
    always_comb begin
        logic found_isr;
        found_isr        = 1'b0;
        highest_isr_mask = 8'h00;
        highest_isr_idx  = 3'd0;
        for (int i = 0; i < 8; i++) begin
            logic [2:0] idx;
            idx = prio_base + 3'(i);
            if (!found_isr && isr[idx]) begin
                found_isr        = 1'b1;
                highest_isr_mask = 8'h01 << idx;
                highest_isr_idx  = idx;
            end
        end
    end

    logic poll_ack;
    assign poll_ack = cs_rd && poll_mode;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            init_state  <= INIT_DONE;
            icw4_needed <= 1'b0;
            single_mode <= 1'b1;
            level_trig  <= 1'b0;
            auto_eoi    <= 1'b0;
            vec_base    <= 5'd0;
            icw3        <= 8'h00;
            irr         <= 8'h00;
            isr         <= 8'h00;
            imr         <= 8'hFF;
            ir_prev     <= 8'h00;
            prio_base   <= 3'd0;
            read_isr    <= 1'b0;
            poll_mode   <= 1'b0;
            sfnm        <= 1'b0;
        end else begin
            ir_prev <= ir;

            // Sample IR lines into IRR
            for (int i = 0; i < 8; i++) begin
                if (level_trig) begin
                    irr[i] <= ir[i];
                end else begin
                    if (ir[i] && !ir_prev[i])
                        irr[i] <= 1'b1;
                end
            end

            // Clear poll mode on read
            if (cs_rd && poll_mode)
                poll_mode <= 1'b0;

            // Interrupt acknowledge from the 80186 PCB: also drops unmasked requests that have gone
            if (inta && pending) begin
                if (!level_trig)
                    irr <= (irr & (ir | imr) & ~(live_found ? (8'h01 << live_ir) : 8'h00)) | (ir & ~ir_prev);
                if (!auto_eoi && live_found)
                    isr[live_ir] <= 1'b1;
            end

            // OCW3 Poll read
            if (poll_ack && pending) begin
                if (!level_trig)
                    irr <= (irr & ~best_mask) | (ir & ~ir_prev);
                if (!auto_eoi)
                    isr <= isr | best_mask;
            end

            // Host register writes
            if (cs_wr) begin
                if (!a0) begin
                    if (wdata[4]) begin
                        // ICW1
                        icw4_needed <= wdata[0];
                        single_mode <= wdata[1];
                        level_trig  <= wdata[3];
                        init_state  <= INIT_ICW2;
                        imr         <= 8'h00;
                        isr         <= 8'h00;
                        irr         <= 8'h00;
                        prio_base   <= 3'd0;
                        read_isr    <= 1'b0;
                        poll_mode   <= 1'b0;
                        auto_eoi    <= 1'b0;
                        sfnm        <= 1'b0;
                    end else if (!wdata[3]) begin
                        // OCW2: EOI and rotation commands
                        case (wdata[7:5])
                            3'b001: begin // Non-specific EOI
                                isr <= isr & ~highest_isr_mask;
                            end
                            3'b011: begin // Specific EOI
                                isr[wdata[2:0]] <= 1'b0;
                            end
                            3'b101: begin // Rotate on non-specific EOI
                                isr       <= isr & ~highest_isr_mask;
                                prio_base <= highest_isr_idx + 3'd1;
                            end
                            3'b110: begin // Set priority
                                prio_base <= wdata[2:0] + 3'd1;
                            end
                            3'b111: begin // Rotate on specific EOI
                                isr[wdata[2:0]] <= 1'b0;
                                prio_base       <= wdata[2:0] + 3'd1;
                            end
                            default: ;
                        endcase
                    end else begin
                        // OCW3: IRR/ISR read select and Poll mode
                        if (wdata[1])
                            read_isr <= wdata[0];
                        poll_mode <= wdata[2];
                    end
                end else begin
                    // A0 = 1: ICW2, ICW3, ICW4, or OCW1 (IMR)
                    case (init_state)
                        INIT_ICW2: begin
                            vec_base <= wdata[7:3];
                            if (!single_mode)
                                init_state <= INIT_ICW3;
                            else if (icw4_needed)
                                init_state <= INIT_ICW4;
                            else
                                init_state <= INIT_DONE;
                        end
                        INIT_ICW3: begin
                            icw3 <= wdata;
                            if (icw4_needed)
                                init_state <= INIT_ICW4;
                            else
                                init_state <= INIT_DONE;
                        end
                        INIT_ICW4: begin
                            auto_eoi   <= wdata[1];
                            sfnm       <= wdata[4];
                            init_state <= INIT_DONE;
                        end
                        default: begin
                            // OCW1: IMR
                            imr <= wdata;
                        end
                    endcase
                end
            end
        end
    end

endmodule
