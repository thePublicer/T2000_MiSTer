//============================================================================
//  Intel 80186 instruction timing (8.000 MHz)
//
//  The s80x86 core works at 56 MHz and finishes most instructions early. This
//  unit holds back the next instruction until the clocks in the iAPX 186 data
//  sheet have gone by (Technical Reference, "80186 Instruction Timings"), and
//  spaces out the instruction fetches like the real bus: 4 clocks per word
//  plus wait states, after data cycles, DMA and refresh have had theirs.
//============================================================================

`default_nettype none

module i80186_timing (
    input  logic        clk,
    input  logic        reset,
    input  logic        ce_cpu,             // 8 MHz

    // From the core. The instruction fields are valid from the clock after insn_start.
    input  logic        insn_start,
    input  logic [7:0]  opcode,
    input  logic [7:0]  modrm,
    input  logic        rep,                // REP prefix
    input  logic        prefix,             // Segment override
    input  logic        lock,
    input  logic [4:0]  imm_count,          // Shift count in the instruction
    input  logic [4:0]  enter_level,
    input  logic [4:0]  cl,
    input  logic        rep_next,           // One more round of a repeated string instruction
    input  logic        flush,              // Jump taken: prefetch queue emptied
    input  logic        inta,               // Interrupt accepted
    input  logic        inta_ext,           // ... with a vector from the 8259As

    // CPU data cycles
    input  logic        data_ack,
    input  logic        data_second,        // Second half of a word at an odd address
    input  logic [1:0]  data_waits,
    input  logic        data_ram,

    // Cycles that take the bus away from the CPU
    input  logic        dma_ack,
    input  logic [1:0]  dma_waits,
    input  logic        vid_ack,            // CRT 9007 reading the screen, one word

    // Instruction fetches
    input  logic        fetch_req,
    input  logic        fetch_stale,        // Its result is thrown away (jump taken)
    input  logic        fetch_ack,
    input  logic [1:0]  fetch_waits,
    input  logic        fetch_ram,
    output logic        fetch_go,

    output logic        hold                // Do not start the next instruction or round
);

    localparam logic [9:0] BUS_CYCLE      = 10'd4;
    localparam logic [9:0] VID_CYCLE      = 10'd3;   // One character clock, about 360 ns
    localparam logic [9:0] REFRESH_CYCLE  = 10'd3;   // A refresh is added to the end of a RAM cycle
    localparam logic [6:0] REFRESH_PERIOD = 7'd120;  // 15 us

    // ---------------------------------------------------------------------
    // Data sheet clocks (jumps: not taken; repeated string instructions: the fixed part)
    // ---------------------------------------------------------------------
    wire       mem = (modrm[7:6] != 2'b11);
    wire       w   = opcode[0];
    wire [2:0] sub = modrm[5:3];
    wire [9:0] shifts = {5'd0, opcode[4] ? cl : imm_count};

    logic [9:0] clocks;
    always_comb begin
        clocks = 10'd2;                     // Flag instructions, CBW, LAHF, HLT
        casez (opcode)
            8'b00??_?0??: clocks = mem ? 10'd10 : 10'd3;        // ALU reg/mem
            8'b00??_?10?: clocks = w ? 10'd4 : 10'd3;           // ALU accumulator, immediate
            8'b000?_?110: clocks = 10'd9;                       // PUSH segment
            8'b000?_?111: clocks = 10'd8;                       // POP segment
            8'h27, 8'h2F: clocks = 10'd4;                       // DAA DAS
            8'h37:        clocks = 10'd8;                       // AAA
            8'h3F:        clocks = 10'd7;                       // AAS
            8'b0100_????: clocks = 10'd3;                       // INC DEC register
            8'b0101_????: clocks = 10'd10;                      // PUSH POP register
            8'h60:        clocks = 10'd36;                      // PUSHA
            8'h61:        clocks = 10'd51;                      // POPA
            8'h62:        clocks = 10'd34;                      // BOUND
            8'h68, 8'h6A: clocks = 10'd10;                      // PUSH immediate
            8'h69:        clocks = mem ? 10'd36 : 10'd30;       // IMUL immediate
            8'h6B:        clocks = mem ? 10'd29 : 10'd23;
            8'b0110_11??: clocks = rep ? 10'd8 : 10'd14;        // INS OUTS
            8'b0111_????: clocks = 10'd4;                       // Conditional jumps
            8'b1000_00??: clocks = (sub == 3'd7) ? (mem ? 10'd10 : 10'd3)   // CMP
                                                 : (mem ? 10'd16 : 10'd4);  // ALU immediate
            8'h84, 8'h85: clocks = mem ? 10'd10 : 10'd3;        // TEST
            8'h86, 8'h87: clocks = mem ? 10'd17 : 10'd4;        // XCHG
            8'h88, 8'h89: clocks = mem ? 10'd12 : 10'd2;        // MOV
            8'h8A, 8'h8B: clocks = mem ? 10'd9  : 10'd2;
            8'h8C:        clocks = mem ? 10'd11 : 10'd2;
            8'h8D:        clocks = 10'd6;                       // LEA
            8'h8E:        clocks = mem ? 10'd9  : 10'd2;
            8'h8F:        clocks = mem ? 10'd20 : 10'd10;       // POP memory
            8'b1001_0???: clocks = 10'd3;                       // XCHG accumulator, NOP
            8'h99:        clocks = 10'd4;                       // CWD
            8'h9A:        clocks = 10'd23;                      // CALL far
            8'h9B:        clocks = 10'd6;                       // WAIT
            8'h9C:        clocks = 10'd9;                       // PUSHF
            8'h9D:        clocks = 10'd8;                       // POPF
            8'h9E:        clocks = 10'd3;                       // SAHF
            8'hA0, 8'hA1: clocks = 10'd9;                       // MOV accumulator, memory
            8'hA2, 8'hA3: clocks = 10'd8;
            8'hA4, 8'hA5: clocks = rep ? 10'd8 : 10'd14;        // MOVS
            8'hA6, 8'hA7: clocks = rep ? 10'd5 : 10'd22;        // CMPS
            8'hA8, 8'hA9: clocks = w ? 10'd4 : 10'd3;           // TEST accumulator
            8'hAA, 8'hAB: clocks = rep ? 10'd6 : 10'd10;        // STOS
            8'hAC, 8'hAD: clocks = rep ? 10'd6 : 10'd12;        // LODS
            8'hAE, 8'hAF: clocks = rep ? 10'd5 : 10'd15;        // SCAS
            8'b1011_????: clocks = opcode[3] ? 10'd4 : 10'd3;   // MOV register, immediate
            8'hC0, 8'hC1,
            8'hD2, 8'hD3: clocks = shifts + (mem ? 10'd17 : 10'd5); // Shift by a count
            8'hC2:        clocks = 10'd18;                      // RET
            8'hC3:        clocks = 10'd16;
            8'hC4, 8'hC5: clocks = 10'd18;                      // LES LDS
            8'hC6:        clocks = mem ? 10'd12 : 10'd3;        // MOV immediate
            8'hC7:        clocks = mem ? 10'd13 : 10'd4;
            8'hC8:        clocks = (enter_level == 5'd0) ? 10'd15
                                 : (enter_level == 5'd1) ? 10'd25
                                 : {1'b0, enter_level, 4'd0} + 10'd6;  // 22 + 16 (n - 1)
            8'hC9:        clocks = 10'd8;                       // LEAVE
            8'hCA:        clocks = 10'd25;                      // RETF
            8'hCB:        clocks = 10'd22;
            8'hCC:        clocks = 10'd45;                      // INT 3
            8'hCD:        clocks = 10'd47;                      // INT
            8'hCE:        clocks = 10'd4;                       // INTO
            8'hCF:        clocks = 10'd28;                      // IRET
            8'hD0, 8'hD1: clocks = mem ? 10'd15 : 10'd2;        // Shift by 1
            8'hD4:        clocks = 10'd19;                      // AAM
            8'hD5:        clocks = 10'd15;                      // AAD
            8'hD7:        clocks = 10'd11;                      // XLAT
            8'b1101_1???: clocks = 10'd6;                       // ESC
            8'hE0, 8'hE1,
            8'hE2:        clocks = 10'd6;                       // LOOP
            8'hE3:        clocks = 10'd5;                       // JCXZ
            8'hE4, 8'hE5: clocks = 10'd10;                      // IN
            8'hE6, 8'hE7: clocks = 10'd9;                       // OUT
            8'hE8:        clocks = 10'd14;                      // CALL
            8'hE9, 8'hEA,
            8'hEB:        clocks = 10'd13;                      // JMP
            8'hEC, 8'hED: clocks = 10'd8;                       // IN dx
            8'hEE, 8'hEF: clocks = 10'd7;                       // OUT dx
            8'hF6, 8'hF7:
                case (sub)
                    3'd0, 3'd1: clocks = mem ? 10'd10 : 10'd4;  // TEST immediate
                    3'd2, 3'd3: clocks = mem ? 10'd10 : 10'd3;  // NOT NEG
                    3'd4:       clocks = (w ? 10'd36 : 10'd27) + (mem ? 10'd6 : 10'd0); // MUL
                    3'd5:       clocks = (w ? 10'd35 : 10'd26) + (mem ? 10'd6 : 10'd0); // IMUL
                    3'd6:       clocks = (w ? 10'd38 : 10'd29) + (mem ? 10'd6 : 10'd0); // DIV
                    default:    clocks = (w ? 10'd57 : 10'd48) + (mem ? 10'd6 : 10'd0); // IDIV
                endcase
            8'hFE, 8'hFF:
                case (sub)
                    3'd0, 3'd1: clocks = mem ? 10'd15 : 10'd3;  // INC DEC
                    3'd2:       clocks = mem ? 10'd19 : 10'd13; // CALL indirect
                    3'd3:       clocks = 10'd38;                // CALL far indirect
                    3'd4:       clocks = mem ? 10'd17 : 10'd11; // JMP indirect
                    3'd5:       clocks = 10'd26;                // JMP far indirect
                    default:    clocks = mem ? 10'd16 : 10'd10; // PUSH memory
                endcase
            default: ;
        endcase
    end

    // One round of a repeated string instruction
    logic [9:0] rep_clocks;
    always_comb begin
        case (opcode[3:1])
            3'b011:  rep_clocks = 10'd22;                       // CMPS
            3'b101:  rep_clocks = 10'd9;                        // STOS
            3'b110:  rep_clocks = opcode[7] ? 10'd11 : 10'd8;   // LODS, INS
            3'b111:  rep_clocks = opcode[7] ? 10'd15 : 10'd8;   // SCAS, OUTS
            default: rep_clocks = 10'd8;                        // MOVS
        endcase
    end

    // What a taken jump adds. Unconditional ones include it already.
    logic [9:0] taken_clocks;
    always_comb begin
        casez (opcode)
            8'b0111_????:        taken_clocks = 10'd9;          // Conditional jumps
            8'hE0, 8'hE1, 8'hE2,
            8'hE3:               taken_clocks = 10'd10;         // LOOP JCXZ
            8'hCE:               taken_clocks = 10'd44;         // INTO
            default:             taken_clocks = 10'd0;
        endcase
    end

    // ---------------------------------------------------------------------
    // RAM refresh: every 15 us, on the next RAM cycle
    // ---------------------------------------------------------------------
    logic [6:0] refresh_cnt;
    logic       refresh_due;
    logic       fetch_start;
    wire        refresh_data  = refresh_due && data_ack && data_ram;
    wire        refresh_fetch = refresh_due && fetch_start && fetch_ram && !refresh_data;

    always_ff @(posedge clk) begin
        if (reset) begin
            refresh_cnt <= 7'd0;
            refresh_due <= 1'b0;
        end else begin
            if (refresh_data || refresh_fetch) refresh_due <= 1'b0;
            if (ce_cpu) begin
                refresh_cnt <= refresh_cnt + 7'd1;
                if (refresh_cnt == REFRESH_PERIOD - 7'd1) begin
                    refresh_cnt <= 7'd0;
                    refresh_due <= 1'b1;
                end
            end
        end
    end

    // ---------------------------------------------------------------------
    // Clocks left for the CPU (exec_cnt) and for the bus (bus_cnt)
    // ---------------------------------------------------------------------
    logic [9:0] exec_cnt, bus_cnt;
    logic [2:0] dma_cnt;                    // The rest of a DMA cycle. The CPU's own count stands still.
                                            // Not added up: disk DMA here can outrun the real bus.
    logic       start_r;                    // The instruction fields are valid now
    logic       jump_ok;                    // A flush now comes from this instruction, not an interrupt
    logic       refill;                     // Queue emptied, first fetch still to come

    wire       cpu_tick = ce_cpu && (dma_cnt == 3'd0);
    wire [9:0] lost = vid_ack ? VID_CYCLE : 10'd0;
    wire [9:0] data_extra = (data_ack ? {8'd0, data_waits} : 10'd0) + (refresh_data ? REFRESH_CYCLE : 10'd0);

    wire [9:0] exec_add = (start_r  ? clocks + (prefix ? 10'd2 : 10'd0) + (lock ? 10'd2 : 10'd0) : 10'd0)
                        + (rep_next ? rep_clocks : 10'd0)
                        + ((flush && jump_ok) ? taken_clocks : 10'd0)
                        + (inta     ? 10'd42 : 10'd0)
                        + (inta_ext ? 10'd13 : 10'd0)
                        + ((data_ack && data_second) ? BUS_CYCLE : 10'd0)
                        + ((fetch_start && refill) ? {8'd0, fetch_waits} : 10'd0)
                        + data_extra + lost;
    wire [9:0] bus_add  = (data_ack    ? BUS_CYCLE : 10'd0)
                        + (fetch_start ? BUS_CYCLE + {8'd0, fetch_waits} : 10'd0)
                        + (refresh_fetch ? REFRESH_CYCLE : 10'd0)
                        + data_extra + lost;

    function automatic logic [9:0] count(input logic [9:0] now, input logic [9:0] add, input logic tick);
        logic [10:0] sum;
        sum = {1'b0, now} + {1'b0, add} - ((tick && now != 10'd0) ? 11'd1 : 11'd0);
        return sum[10] ? 10'h3FF : sum[9:0];
    endfunction

    always_ff @(posedge clk) begin
        if (reset) begin
            exec_cnt <= 10'd0;
            bus_cnt  <= 10'd0;
            dma_cnt  <= 3'd0;
            start_r  <= 1'b0;
            jump_ok  <= 1'b0;
        end else begin
            exec_cnt <= count(exec_cnt, exec_add, cpu_tick);
            bus_cnt  <= count(bus_cnt, bus_add, cpu_tick);
            if (dma_ack)                         dma_cnt <= 3'd4 + {1'b0, dma_waits};
            else if (ce_cpu && dma_cnt != 3'd0)  dma_cnt <= dma_cnt - 3'd1;
            start_r  <= insn_start;
            if (inta)            jump_ok <= 1'b0;
            else if (insn_start) jump_ok <= 1'b1;
        end
    end

    assign hold = start_r || (exec_cnt != 10'd0) || (dma_cnt != 3'd0);

    // ---------------------------------------------------------------------
    // Fetches wait for a free bus. After a jump the first one runs in the last
    // clocks of the jump, so the queue starts out as empty as in the real chip.
    // ---------------------------------------------------------------------
    logic fetch_active;
    wire  bus_free = (bus_cnt == 10'd0) && (dma_cnt == 3'd0) && !(refill && (exec_cnt > BUS_CYCLE)) && !flush;
    assign fetch_go    = fetch_req && (fetch_active || fetch_stale || bus_free);
    assign fetch_start = fetch_req && !fetch_active && !fetch_stale && bus_free;

    always_ff @(posedge clk) begin
        if (reset) begin
            fetch_active <= 1'b0;
            refill       <= 1'b0;
        end else begin
            if (fetch_ack)        fetch_active <= 1'b0;
            else if (fetch_start) fetch_active <= 1'b1;
            if (flush)            refill <= 1'b1;
            else if (fetch_start) refill <= 1'b0;
        end
    end

endmodule
