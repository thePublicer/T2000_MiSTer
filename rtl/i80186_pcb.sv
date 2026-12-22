//============================================================================
//  1984 Mindset Personal Computer - MiSTer FPGA Core
//  Intel 80186 Integrated Peripheral Control Block (PCB)
//
//  Implements the 256-byte relocatable 80186 on-chip peripheral block:
//    - Relocation Register (RELREG, offset 0xFE, default 0x20FF -> I/O 0xFF00)
//    - Interrupt Controller (0x20-0x3E): INT0-INT3, Timer0-2, DMA0-1, EOI, POLL
//    - 3 Programmable Timers (0x50-0x66): 1.5 MHz (CLKOUT/4), ALT, CONT, T2 prescale
//    - Chip-Select Control Registers (0xA0-0xA8): UMCS, LMCS, PACS, MMCS, MPCS
//    - 2-Channel Bus-Master DMA Controller (0xC0-0xDA): Mem/IO, 8/16-bit, DRQ/T2/Unsync
//============================================================================

`default_nettype none

module i80186_pcb (
    input  logic        clk,
    input  logic        reset,
    input  logic        ce_cpu,         // CPU clock reference (8.000 MHz on Tandy 2000 -> timers at 2.0 MHz)

    // PCB register bus (from CPU, decoded via reloc_is_mem / reloc_base)
    input  logic        reg_access,
    input  logic        reg_wr_en,
    input  logic [1:0]  reg_bytesel,
    input  logic [7:1]  reg_addr,       // word offset 0x00..0x7F (byte offset 0x00..0xFE)
    input  logic [15:0] reg_wdata,
    output logic [15:0] reg_rdata,
    output logic        reg_ack,

    // Relocation decode outputs for top-level bus router
    output logic        reloc_is_mem,   // 0 = I/O space (base = reloc_base[7:0]<<8), 1 = Mem space (base = reloc_base<<8)
    output logic [11:0] reloc_base,

    // Chip-select wait states (CPU timing)
    output logic [7:0]  ucs_base,       // Start of the upper memory area, A17-A10
    output logic [1:0]  ucs_waits,
    output logic [1:0]  pcs_lo_waits,   // PCS0-3: I/O 000h-1FFh
    output logic [1:0]  pcs_hi_waits,   // PCS4-6: I/O 200h-37Fh

    // CPU interrupt interface (directly connects to s80x86 Core)
    output logic        cpu_intr,
    output logic [7:0]  cpu_irq,
    input  logic        cpu_inta,

    // External interrupt inputs (INT0..INT3) & cascade slave 8259A vector/ack (INT0, INT1)
    input  logic [3:0]  ext_int,
    input  logic [7:0]  slave_vec_0,
    input  logic [7:0]  slave_vec_1,
    output logic [1:0]  ext_inta,

    // External timer inputs/outputs
    input  logic [1:0]  tmrin,
    output logic [1:0]  tmrout,

    // External DMA request inputs (DRQ0, DRQ1)
    input  logic [1:0]  ext_drq,

    // Bus-master DMA interface (Memory and I/O space)
    output logic        dma_req,
    output logic        dma_is_io,
    output logic [19:1] dma_addr,
    output logic        dma_wr_en,
    output logic [1:0]  dma_bytesel,
    output logic [15:0] dma_wdata,
    input  logic [15:0] dma_rdata,
    input  logic        dma_ack,
    output logic        dma_unsync_active
);

    // =========================================================================
    // Relocation & Chip-Select Registers
    // =========================================================================
    logic [15:0] relreg;
    logic [15:0] umcs, lmcs, pacs, mmcs, mpcs;

    assign reloc_is_mem = relreg[12];
    assign reloc_base   = relreg[11:0];

    assign ucs_base     = umcs[13:6];
    assign ucs_waits    = umcs[1:0];
    assign pcs_lo_waits = pacs[1:0];
    assign pcs_hi_waits = mpcs[1:0];

    // =========================================================================
    // Timer Prescaler: CLKOUT / 4 = 6 MHz / 4 = 1.5 MHz
    // =========================================================================
    logic [1:0] tmr_div4;
    logic       ce_tmr;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            tmr_div4 <= 2'd0;
        end else if (ce_cpu) begin
            tmr_div4 <= tmr_div4 + 2'd1;
        end
    end
    assign ce_tmr = ce_cpu && (tmr_div4 == 2'd3);

    // Edge detection for external TMRIN[1:0]
    logic [1:0] tmrin_d;
    logic [1:0] tmrin_rise;
    always_ff @(posedge clk or posedge reset) begin
        if (reset)
            tmrin_d <= 2'b00;
        else
            tmrin_d <= tmrin;
    end
    assign tmrin_rise = tmrin & ~tmrin_d;

    // =========================================================================
    // 3 Programmable Timers (Timer 0, 1, 2)
    // =========================================================================
    logic [15:0] tmr_cnt  [0:2];
    logic [15:0] tmr_maxa [0:2];
    logic [15:0] tmr_maxb [0:1];
    logic [15:0] tmr_con  [0:2];
    logic [2:0]  tmr_irq_pulse;
    logic        tmr2_ovf_pulse;

    // Helper: active compare target for each timer
    logic [15:0] tmr_target [0:2];
    assign tmr_target[0] = (tmr_con[0][1] && tmr_con[0][12]) ? tmr_maxb[0] : tmr_maxa[0];
    assign tmr_target[1] = (tmr_con[1][1] && tmr_con[1][12]) ? tmr_maxb[1] : tmr_maxa[1];
    assign tmr_target[2] = tmr_maxa[2];

    // Timer 2 ticks on ce_tmr when enabled (bit 15)
    logic tmr2_tick;
    logic [15:0] tmr2_next_cnt;
    assign tmr2_tick     = tmr_con[2][15] && ce_tmr;
    assign tmr2_next_cnt = tmr_cnt[2] + 16'd1;
    assign tmr2_ovf_pulse = tmr2_tick && (tmr2_next_cnt == tmr_target[2]);

    // Timer 0/1 tick sources: internal ce_tmr (P=0,EXT=0), Timer 2 ovf (P=1,EXT=0), or TMRIN rising edge (EXT=1)
    logic [1:0] tmr01_tick;
    logic [15:0] tmr0_next_cnt, tmr1_next_cnt;
    logic [1:0] tmr01_ovf;

    assign tmr01_tick[0] = tmr_con[0][15] && (
        tmr_con[0][2] ? tmrin_rise[0] :
        // EXT=0, RTG=0: TMRIN level gates counting (high = count, low = hold)
        ((tmr_con[0][4] || tmrin[0]) &&
         (tmr_con[0][3] ? tmr2_ovf_pulse : ce_tmr))
    );
    assign tmr01_tick[1] = tmr_con[1][15] && (
        tmr_con[1][2] ? tmrin_rise[1] :
        // EXT=0, RTG=0: TMRIN level gates counting (high = count, low = hold)
        ((tmr_con[1][4] || tmrin[1]) &&
         (tmr_con[1][3] ? tmr2_ovf_pulse : ce_tmr))
    );

    assign tmr0_next_cnt = tmr_cnt[0] + 16'd1;
    assign tmr1_next_cnt = tmr_cnt[1] + 16'd1;
    assign tmr01_ovf[0]  = tmr01_tick[0] && (tmr0_next_cnt == tmr_target[0]);
    assign tmr01_ovf[1]  = tmr01_tick[1] && (tmr1_next_cnt == tmr_target[1]);

    assign tmr_irq_pulse[0] = tmr01_ovf[0]   && tmr_con[0][13];
    assign tmr_irq_pulse[1] = tmr01_ovf[1]   && tmr_con[1][13];
    assign tmr_irq_pulse[2] = tmr2_ovf_pulse && tmr_con[2][13];

    // =========================================================================
    // Interrupt Controller State
    // =========================================================================
    logic [7:0]  intr_vec;          // INTVEC (iRMX base)
    logic [2:0]  intr_primsk;       // Priority mask (0..7)
    logic [7:0]  intr_in_service;   // Bit 0: Timer, 2: DMA0, 3: DMA1, 4..7: INT0..3
    logic [7:0]  intr_request;      // Bits 2..7 (bit 0 comes from |intr_status[2:0])
    logic [15:0] intr_status;       // Bits [2:0] = Timer 0/1/2 pending, bit 15 = DHLT
    logic [3:0]  intr_tcu_con;      // [3]=MSK, [2:0]=PRI
    logic [3:0]  intr_dma_con [0:1];// [3]=MSK, [2:0]=PRI
    logic [6:0]  intr_ext_con [0:3];// [6]=SFNM, [5]=C, [4]=LTM, [3]=MSK, [2:0]=PRI
    logic [3:0]  ext_int_prev;

    // Combinational priority resolution (matches Intel 80186 & MAME i186.cpp)
    logic        pic_pending;
    logic [7:0]  pic_vector;
    logic [7:0]  pic_ack_mask;
    logic [15:0] poll_status;

    always_comb begin
        logic        found_irq;
        logic        blocked;
        logic [7:0]  vec;
        logic [7:0]  amask;

        found_irq = 1'b0;
        blocked   = 1'b0;
        vec       = 8'h00;
        amask     = 8'h00;

        for (int pri = 0; pri < 8; pri++) begin
            if (!found_irq && !blocked && (pri <= int'(intr_primsk))) begin
                // 1) Timer interrupt group (bit 0)
                if (!intr_tcu_con[3] && (int'(intr_tcu_con[2:0]) == pri)) begin
                    if (intr_in_service[0]) begin
                        blocked = 1'b1;
                    end else if (|intr_status[2:0]) begin
                        found_irq = 1'b1;
                        amask     = 8'h01;
                        if (intr_status[0])
                            vec = 8'h08; // Timer 0
                        else if (intr_status[1])
                            vec = 8'h12; // Timer 1
                        else
                            vec = 8'h13; // Timer 2
                    end
                end

                // 2) DMA0 and DMA1 interrupts (bits 2, 3)
                for (int d = 0; d < 2; d++) begin
                    if (!found_irq && !blocked && !intr_dma_con[d][3] && (int'(intr_dma_con[d][2:0]) == pri)) begin
                        if (intr_in_service[2 + d]) begin
                            blocked = 1'b1;
                        end else if (intr_request[2 + d]) begin
                            found_irq = 1'b1;
                            amask     = 8'h04 << d;
                            vec       = 8'h0A + 8'(d);
                        end
                    end
                end

                // 3) External INT0..INT3 interrupts (bits 4..7)
                for (int e = 0; e < 4; e++) begin
                    if (!found_irq && !blocked && !intr_ext_con[e][3] && (int'(intr_ext_con[e][2:0]) == pri)) begin
                        if (intr_in_service[4 + e] && !intr_ext_con[e][6]) begin
                            blocked = 1'b1;
                        end else if (intr_request[4 + e]) begin
                            found_irq = 1'b1;
                            amask     = 8'h10 << e;
                            if (e == 0 && intr_ext_con[0][5])
                                vec = slave_vec_0;
                            else if (e == 1 && intr_ext_con[1][5])
                                vec = slave_vec_1;
                            else
                                vec = 8'h0C + 8'(e);
                        end else if (intr_in_service[4 + e] && intr_ext_con[e][6]) begin
                            blocked = 1'b1;
                        end
                    end
                end
            end
        end

        pic_pending  = found_irq;
        pic_vector   = vec;
        pic_ack_mask = amask;
        poll_status  = {found_irq, 7'b0, vec};
    end

    assign cpu_intr = pic_pending;
    assign cpu_irq  = pic_vector;

    // =========================================================================
    // 2-Channel DMA Controller State & Bus-Master FSM
    // =========================================================================
    logic [19:0] dma_src [0:1];
    logic [19:0] dma_dst [0:1];
    logic [15:0] dma_tc  [0:1];
    logic [15:0] dma_con [0:1];
    logic [3:0]  dma_latency;
    logic        dma_last_ch;
    logic [1:0]  dma_tmr_pend;  // Latched Timer 2 DMA trigger per channel

    // Control bit helpers
    //   [15] DEST_MIO, [14:13] DEST_DEC/INC, [12] SRC_MIO, [11:10] SRC_DEC/INC,
    //   [9] TC_STOP, [8] INT_ZERO, [7:6] SYNC, [5] PRI, [4] TDRQ, [2] CHG, [1] ST_STOP, [0] WORD
    logic [1:0] dma_ch_ready;
    always_comb begin
        for (int c = 0; c < 2; c++) begin
            logic st_en;
            logic unsync;
            logic ext_sync;
            st_en    = dma_con[c][1] && !intr_status[15];
            unsync   = (dma_con[c][7:6] == 2'b00) && !dma_con[c][4];
            ext_sync = (dma_con[c][7:6] != 2'b00) && ext_drq[c];
            dma_ch_ready[c] = st_en && (dma_latency == 4'd0) &&
                              (unsync || ext_sync || dma_tmr_pend[c]);
        end
    end

    // Real 80186 holds off the CPU during unsynchronized DMA bursts until TC reaches 0
    assign dma_unsync_active =
        (dma_con[0][1] && !intr_status[15] && (dma_con[0][7:6] == 2'b00) && !dma_con[0][4]) ||
        (dma_con[1][1] && !intr_status[15] && (dma_con[1][7:6] == 2'b00) && !dma_con[1][4]);

    typedef enum logic [2:0] {
        DMA_IDLE  = 3'd0,
        DMA_RD_LO = 3'd1,
        DMA_RD_HI = 3'd2,
        DMA_WR_LO = 3'd3,
        DMA_WR_HI = 3'd4
    } dma_fsm_t;

    dma_fsm_t    dma_state;
    logic        dma_act_ch;
    logic [7:0]  dma_buf_lo;
    logic [7:0]  dma_buf_hi;

    // Active channel aliases for FSM
    logic [19:0] act_src;
    logic [19:0] act_dst;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] act_con;
    /* verilator lint_on UNUSEDSIGNAL */
    logic        act_word;
    assign act_src  = dma_src[dma_act_ch];
    assign act_dst  = dma_dst[dma_act_ch];
    assign act_con  = dma_con[dma_act_ch];
    assign act_word = act_con[0];

    // Next address for unaligned 16-bit second half
    logic [19:1] src_addr_next;
    logic [19:1] dst_addr_next;
    assign src_addr_next = act_src[19:1] + 19'd1;
    assign dst_addr_next = act_dst[19:1] + 19'd1;

    // Drive bus-master DMA outputs from FSM state
    always_comb begin
        dma_req     = 1'b0;
        dma_is_io   = 1'b0;
        dma_addr    = 19'd0;
        dma_wr_en   = 1'b0;
        dma_bytesel = 2'b00;
        dma_wdata   = 16'h0000;

        case (dma_state)
            DMA_RD_LO: begin
                dma_req     = 1'b1;
                dma_is_io   = ~act_con[12]; // SRC_MIO: 1=Mem, 0=IO
                dma_addr    = act_src[19:1];
                dma_wr_en   = 1'b0;
                if (act_word && !act_src[0])
                    dma_bytesel = 2'b11;
                else
                    dma_bytesel = act_src[0] ? 2'b10 : 2'b01;
            end
            DMA_RD_HI: begin
                dma_req     = 1'b1;
                dma_is_io   = ~act_con[12];
                dma_addr    = src_addr_next;
                dma_wr_en   = 1'b0;
                dma_bytesel = 2'b01;
            end
            DMA_WR_LO: begin
                dma_req     = 1'b1;
                dma_is_io   = ~act_con[15]; // DEST_MIO: 1=Mem, 0=IO
                dma_addr    = act_dst[19:1];
                dma_wr_en   = 1'b1;
                if (act_word && !act_dst[0]) begin
                    dma_bytesel = 2'b11;
                    dma_wdata   = {dma_buf_hi, dma_buf_lo};
                end else begin
                    dma_bytesel = act_dst[0] ? 2'b10 : 2'b01;
                    dma_wdata   = {dma_buf_lo, dma_buf_lo};
                end
            end
            DMA_WR_HI: begin
                dma_req     = 1'b1;
                dma_is_io   = ~act_con[15];
                dma_addr    = dst_addr_next;
                dma_wr_en   = 1'b1;
                dma_bytesel = 2'b01;
                dma_wdata   = {dma_buf_hi, dma_buf_hi};
            end
            default: ;
        endcase
    end

    // Detect completion of a single DMA transfer (byte or word)
    logic dma_xfer_done;
    assign dma_xfer_done =
        ((dma_state == DMA_WR_LO) && dma_ack && !(act_word && act_dst[0])) ||
        ((dma_state == DMA_WR_HI) && dma_ack);

    // =========================================================================
    // Register Write Data Normalization (matches 80186 internal 16-bit bus)
    // =========================================================================
    logic [15:0] wr_val;
    always_comb begin
        if (reg_bytesel == 2'b11)
            wr_val = reg_wdata;
        else if (reg_bytesel == 2'b01)
            wr_val = {8'h00, reg_wdata[7:0]};
        else
            wr_val = {reg_wdata[15:8], 8'h00};
    end

    // Single-cycle PCB register access strobe
    logic reg_fire;
    assign reg_fire = reg_access && !reg_ack;

    // POLL register (0x12) read acts as an interrupt acknowledge
    logic poll_ack;
    assign poll_ack = reg_fire && !reg_wr_en && (reg_addr == 7'h12) && pic_pending;

    // Combined interrupt acknowledge trigger (CPU INTA or POLL read)
    logic do_inta;
    assign do_inta = cpu_inta || poll_ack;

    // External slave 8259A acknowledge strobes (INT0/INT1 cascade mode, C=1)
    assign ext_inta[0] = do_inta && pic_ack_mask[4] && intr_ext_con[0][5];
    assign ext_inta[1] = do_inta && pic_ack_mask[5] && intr_ext_con[1][5];

    // =========================================================================
    // Synchronous State Update: PCB Registers, Timers, PIC, DMA
    // =========================================================================
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            reg_ack         <= 1'b0;
            reg_rdata       <= 16'h0000;

            relreg          <= 16'h20FF;
            umcs            <= 16'hFFFB;
            lmcs            <= 16'h0000;
            pacs            <= 16'h0000;
            mmcs            <= 16'h0000;
            mpcs            <= 16'h0000;

            intr_vec        <= 8'h00;
            intr_primsk     <= 3'd7;
            intr_in_service <= 8'h00;
            intr_request    <= 8'h00;
            intr_status     <= 16'h0000;
            intr_tcu_con    <= 4'hF;
            intr_dma_con[0] <= 4'hF;
            intr_dma_con[1] <= 4'hF;
            intr_ext_con[0] <= 7'h0F;
            intr_ext_con[1] <= 7'h0F;
            intr_ext_con[2] <= 7'h0F;
            intr_ext_con[3] <= 7'h0F;
            ext_int_prev    <= 4'b0000;

            for (int t = 0; t < 3; t++) begin
                tmr_cnt[t]  <= 16'h0000;
                tmr_maxa[t] <= 16'h0000;
                tmr_con[t]  <= 16'h0000;
            end
            tmr_maxb[0]     <= 16'h0000;
            tmr_maxb[1]     <= 16'h0000;
            tmrout          <= 2'b00;

            for (int d = 0; d < 2; d++) begin
                dma_src[d]  <= 20'h00000;
                dma_dst[d]  <= 20'h00000;
                dma_tc[d]   <= 16'h0000;
                dma_con[d]  <= 16'h0000;
            end
            dma_latency     <= 4'd0;
            dma_last_ch     <= 1'b0;
            dma_tmr_pend    <= 2'b00;
            dma_state       <= DMA_IDLE;
            dma_act_ch      <= 1'b0;
            dma_buf_lo      <= 8'h00;
            dma_buf_hi      <= 8'h00;
        end else begin
            // Default single-cycle pulses
            reg_ack <= reg_fire;

            // -----------------------------------------------------------------
            // 1) External Interrupt Edge / Level Tracking
            // -----------------------------------------------------------------
            ext_int_prev <= ext_int;
            for (int e = 0; e < 4; e++) begin
                if (intr_ext_con[e][4] || ((e < 2) && intr_ext_con[e][5])) begin
                    // Level-triggered mode (LTM=1) or cascade mode (C=1): mirror slave INT pin
                    intr_request[4 + e] <= ext_int[e];
                end else if (ext_int[e] && !ext_int_prev[e]) begin
                    // Edge-triggered mode (LTM=0): latch rising edge until INTA
                    intr_request[4 + e] <= 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // 2) Timer Advancement (Timer 0, 1, 2)
            // -----------------------------------------------------------------
            // Timer 2
            if (tmr2_tick) begin
                if (tmr2_ovf_pulse) begin
                    tmr_cnt[2]     <= 16'd0;
                    tmr_con[2][5]  <= 1'b1; // MC flag
                    if (!tmr_con[2][0])
                        tmr_con[2][15] <= 1'b0; // One-shot stop
                    // Trigger Timer 2 DMA requests if configured
                    if (dma_con[0][4] && dma_con[0][1])
                        dma_tmr_pend[0] <= 1'b1;
                    if (dma_con[1][4] && dma_con[1][1])
                        dma_tmr_pend[1] <= 1'b1;
                end else begin
                    tmr_cnt[2] <= tmr2_next_cnt;
                end
            end

            // Timers 0 and 1
            for (int t = 0; t < 2; t++) begin
                if (tmr_con[t][15] && !tmr_con[t][2] && tmr_con[t][4] && tmrin_rise[t]) begin
                    // RTG retrigger on TMRIN rising edge
                    tmr_cnt[t] <= 16'd0;
                end else if (tmr01_tick[t]) begin
                    if (tmr01_ovf[t]) begin
                        tmr_cnt[t]    <= 16'd0;
                        tmr_con[t][5] <= 1'b1; // MC flag
                        // Update TMROUT
                        if (!tmr_con[t][1])
                            tmrout[t] <= 1'b1;
                        else
                            tmrout[t] <= tmr_con[t][12];
                        // Continuous or ALT toggle
                        if (tmr_con[t][0] || (tmr_con[t][1] && !tmr_con[t][12])) begin
                            if (tmr_con[t][1] && !tmr_con[t][12])
                                tmr_con[t][12] <= 1'b1;
                            else
                                tmr_con[t][12] <= 1'b0;
                        end else begin
                            tmr_con[t][15] <= 1'b0;
                            tmr_con[t][12] <= 1'b0;
                        end
                    end else begin
                        tmr_cnt[t] <= (t == 0) ? tmr0_next_cnt : tmr1_next_cnt;
                    end
                end
            end

            // Latch timer interrupt status bits
            if (tmr_irq_pulse[0]) intr_status[0] <= 1'b1;
            if (tmr_irq_pulse[1]) intr_status[1] <= 1'b1;
            if (tmr_irq_pulse[2]) intr_status[2] <= 1'b1;

            // -----------------------------------------------------------------
            // 3) DMA Bus-Master FSM
            // -----------------------------------------------------------------
            if (dma_latency != 4'd0)
                dma_latency <= dma_latency - 4'd1;

            case (dma_state)
                DMA_IDLE: begin
                    if (|dma_ch_ready) begin
                        logic sel_ch;
                        if (!dma_ch_ready[1])
                            sel_ch = 1'b0;
                        else if (!dma_ch_ready[0])
                            sel_ch = 1'b1;
                        else if (dma_con[0][5] && !dma_con[1][5])
                            sel_ch = 1'b0;
                        else if (dma_con[1][5] && !dma_con[0][5])
                            sel_ch = 1'b1;
                        else
                            sel_ch = ~dma_last_ch;

                        dma_act_ch <= sel_ch;
                        dma_last_ch <= sel_ch;
                        dma_tmr_pend[sel_ch] <= 1'b0;
                        dma_state <= DMA_RD_LO;
                    end
                end

                DMA_RD_LO: begin
                    if (dma_ack) begin
                        if (act_word && !act_src[0]) begin
                            dma_buf_lo <= dma_rdata[7:0];
                            dma_buf_hi <= dma_rdata[15:8];
                            dma_state  <= DMA_WR_LO;
                        end else if (act_word && act_src[0]) begin
                            dma_buf_lo <= dma_rdata[15:8];
                            dma_state  <= DMA_RD_HI;
                        end else begin
                            dma_buf_lo <= act_src[0] ? dma_rdata[15:8] : dma_rdata[7:0];
                            dma_buf_hi <= 8'h00;
                            dma_state  <= DMA_WR_LO;
                        end
                    end
                end

                DMA_RD_HI: begin
                    if (dma_ack) begin
                        dma_buf_hi <= dma_rdata[7:0];
                        dma_state  <= DMA_WR_LO;
                    end
                end

                DMA_WR_LO: begin
                    if (dma_ack) begin
                        if (act_word && act_dst[0])
                            dma_state <= DMA_WR_HI;
                        else
                            dma_state <= DMA_IDLE;
                    end
                end

                DMA_WR_HI: begin
                    if (dma_ack)
                        dma_state <= DMA_IDLE;
                end

                default: dma_state <= DMA_IDLE;
            endcase

            // Update DMA pointers, count, termination, and IRQ on transfer completion
            if (dma_xfer_done) begin
                logic [19:0] step;
                logic [15:0] next_tc;
                step    = act_word ? 20'd2 : 20'd1;
                next_tc = dma_tc[dma_act_ch] - 16'd1;

                // Update destination pointer
                case (act_con[14:13])
                    2'b01: dma_dst[dma_act_ch] <= act_dst + step;
                    2'b10: dma_dst[dma_act_ch] <= act_dst - step;
                    default: ;
                endcase

                // Update source pointer
                case (act_con[11:10])
                    2'b01: dma_src[dma_act_ch] <= act_src + step;
                    2'b10: dma_src[dma_act_ch] <= act_src - step;
                    default: ;
                endcase

                dma_tc[dma_act_ch] <= next_tc;

                if (next_tc == 16'd0) begin
                    if (act_con[9] || (act_con[7:6] == 2'b00))
                        dma_con[dma_act_ch][1] <= 1'b0; // Stop channel
                    if (act_con[8]) begin
                        intr_request[2 + dma_act_ch] <= 1'b1;
                    end
                end
            end

            // -----------------------------------------------------------------
            // 4) Interrupt Acknowledge (CPU INTA or POLL read)
            // -----------------------------------------------------------------
            if (do_inta && (pic_ack_mask != 8'h00)) begin
                intr_in_service <= intr_in_service | pic_ack_mask;

                if (pic_ack_mask == 8'h01) begin
                    case (pic_vector)
                        8'h08: intr_status[0] <= tmr_irq_pulse[0];
                        8'h12: intr_status[1] <= tmr_irq_pulse[1];
                        8'h13: intr_status[2] <= tmr_irq_pulse[2];
                        default: ;
                    endcase
                end else if (pic_ack_mask[2]) begin
                    intr_request[2] <= 1'b0;
                end else if (pic_ack_mask[3]) begin
                    intr_request[3] <= 1'b0;
                end else begin
                    for (int e = 0; e < 4; e++) begin
                        if (pic_ack_mask[4 + e])
                            intr_request[4 + e] <= (!intr_ext_con[e][4] && !((e < 2) && intr_ext_con[e][5]))
                                                 ? (ext_int[e] && !ext_int_prev[e])
                                                 : 1'b0;
                    end
                end
            end

            // -----------------------------------------------------------------
            // 5) PCB Register Reads & Writes
            // -----------------------------------------------------------------
            if (reg_fire) begin
                if (!reg_wr_en) begin
                    // Register Read
                    case (reg_addr)
                        7'h10: reg_rdata <= {8'h00, intr_vec};
                        7'h12: reg_rdata <= poll_status; // POLL (also triggers do_inta above)
                        7'h13: reg_rdata <= poll_status; // POLLSTS
                        7'h14: reg_rdata <= {
                            8'h00,
                            intr_ext_con[3][3], intr_ext_con[2][3],
                            intr_ext_con[1][3], intr_ext_con[0][3],
                            intr_dma_con[1][3], intr_dma_con[0][3],
                            1'b0,
                            intr_tcu_con[3]
                        };
                        7'h15: reg_rdata <= {13'd0, intr_primsk};
                        7'h16: reg_rdata <= {8'h00, intr_in_service};
                        7'h17: reg_rdata <= {8'h00, intr_request[7:1], |intr_status[2:0]};
                        7'h18: reg_rdata <= intr_status;
                        7'h19: reg_rdata <= {12'd0, intr_tcu_con};
                        7'h1A: reg_rdata <= {12'd0, intr_dma_con[0]};
                        7'h1B: reg_rdata <= {12'd0, intr_dma_con[1]};
                        7'h1C: reg_rdata <= {9'd0,  intr_ext_con[0]};
                        7'h1D: reg_rdata <= {9'd0,  intr_ext_con[1]};
                        7'h1E: reg_rdata <= {11'd0, intr_ext_con[2][4:0]};
                        7'h1F: reg_rdata <= {11'd0, intr_ext_con[3][4:0]};

                        // Timers 0, 1, 2
                        7'h28: reg_rdata <= tmr_cnt[0];
                        7'h29: reg_rdata <= tmr_maxa[0];
                        7'h2A: reg_rdata <= tmr_maxb[0];
                        7'h2B: reg_rdata <= tmr_con[0];

                        7'h2C: reg_rdata <= tmr_cnt[1];
                        7'h2D: reg_rdata <= tmr_maxa[1];
                        7'h2E: reg_rdata <= tmr_maxb[1];
                        7'h2F: reg_rdata <= tmr_con[1];

                        7'h30: reg_rdata <= tmr_cnt[2];
                        7'h31: reg_rdata <= tmr_maxa[2];
                        7'h33: reg_rdata <= tmr_con[2];

                        // Chip selects
                        7'h50: reg_rdata <= umcs;
                        7'h51: reg_rdata <= lmcs;
                        7'h52: reg_rdata <= pacs;
                        7'h53: reg_rdata <= mmcs;
                        7'h54: reg_rdata <= mpcs;

                        // DMA 0
                        7'h60: reg_rdata <= dma_src[0][15:0];
                        7'h61: reg_rdata <= {12'd0, dma_src[0][19:16]};
                        7'h62: reg_rdata <= dma_dst[0][15:0];
                        7'h63: reg_rdata <= {12'd0, dma_dst[0][19:16]};
                        7'h64: reg_rdata <= dma_tc[0];
                        7'h65: reg_rdata <= dma_con[0];

                        // DMA 1
                        7'h68: reg_rdata <= dma_src[1][15:0];
                        7'h69: reg_rdata <= {12'd0, dma_src[1][19:16]};
                        7'h6A: reg_rdata <= dma_dst[1][15:0];
                        7'h6B: reg_rdata <= {12'd0, dma_dst[1][19:16]};
                        7'h6C: reg_rdata <= dma_tc[1];
                        7'h6D: reg_rdata <= dma_con[1];

                        // Relocation register
                        7'h7F: reg_rdata <= relreg;

                        default: reg_rdata <= 16'h0000;
                    endcase
                end else begin
                    // Register Write
                    case (reg_addr)
                        7'h10: intr_vec <= wr_val[7:0] & 8'hF8;

                        7'h11: begin
                            // EOI register
                            if (!wr_val[15]) begin
                                // Specific EOI by interrupt vector type
                                case (wr_val[4:0])
                                    5'h08, 5'h12, 5'h13: intr_in_service[0] <= 1'b0;
                                    5'h0A: intr_in_service[2] <= 1'b0;
                                    5'h0B: intr_in_service[3] <= 1'b0;
                                    5'h0C: intr_in_service[4] <= 1'b0;
                                    5'h0D: intr_in_service[5] <= 1'b0;
                                    5'h0E: intr_in_service[6] <= 1'b0;
                                    5'h0F: intr_in_service[7] <= 1'b0;
                                    default: ;
                                endcase
                            end else begin
                                // Non-specific EOI: clear highest-priority bit in in_service
                                logic cleared;
                                logic [7:0] next_isr;
                                cleared  = 1'b0;
                                next_isr = intr_in_service;
                                for (int pri = 0; pri < 8; pri++) begin
                                    if (!cleared && (int'(intr_tcu_con[2:0]) == pri) && next_isr[0]) begin
                                        next_isr[0] = 1'b0;
                                        cleared = 1'b1;
                                    end
                                    for (int d = 0; d < 2; d++) begin
                                        if (!cleared && (int'(intr_dma_con[d][2:0]) == pri) && next_isr[2 + d]) begin
                                            next_isr[2 + d] = 1'b0;
                                            cleared = 1'b1;
                                        end
                                    end
                                    for (int e = 0; e < 4; e++) begin
                                        if (!cleared && (int'(intr_ext_con[e][2:0]) == pri) && next_isr[4 + e]) begin
                                            next_isr[4 + e] = 1'b0;
                                            cleared = 1'b1;
                                        end
                                    end
                                end
                                intr_in_service <= next_isr;
                            end
                        end

                        7'h14: begin
                            // IMASK write updates bit 3 (MSK) of each control register
                            intr_tcu_con[3]    <= wr_val[0];
                            intr_dma_con[0][3] <= wr_val[2];
                            intr_dma_con[1][3] <= wr_val[3];
                            intr_ext_con[0][3] <= wr_val[4];
                            intr_ext_con[1][3] <= wr_val[5];
                            intr_ext_con[2][3] <= wr_val[6];
                            intr_ext_con[3][3] <= wr_val[7];
                        end

                        7'h15: intr_primsk       <= wr_val[2:0];
                        7'h16: intr_in_service   <= wr_val[7:0];
                        7'h17: intr_request[3:2] <= wr_val[3:2];
                        7'h18: intr_status       <= (intr_status & ~16'h8007) | (wr_val & 16'h8007);

                        7'h19: intr_tcu_con      <= wr_val[3:0];
                        7'h1A: intr_dma_con[0]   <= wr_val[3:0];
                        7'h1B: intr_dma_con[1]   <= wr_val[3:0];
                        7'h1C: intr_ext_con[0]   <= wr_val[6:0];
                        7'h1D: intr_ext_con[1]   <= wr_val[6:0];
                        7'h1E: intr_ext_con[2]   <= {2'b00, wr_val[4:0]};
                        7'h1F: intr_ext_con[3]   <= {2'b00, wr_val[4:0]};

                        // Timer 0
                        7'h28: tmr_cnt[0]  <= wr_val;
                        7'h29: tmr_maxa[0] <= wr_val;
                        7'h2A: tmr_maxb[0] <= wr_val;
                        7'h2B: begin
                            logic [15:0] nc;
                            nc = (wr_val & ~16'h1FC0) | (tmr_con[0] & 16'h1FC0);
                            if (!wr_val[14]) nc[15] = tmr_con[0][15]; // /INH guards EN
                            nc[14] = 1'b0;
                            if (!nc[1]) nc[12] = 1'b0; // RIU cleared when ALT=0
                            tmr_con[0] <= nc;
                        end

                        // Timer 1
                        7'h2C: tmr_cnt[1]  <= wr_val;
                        7'h2D: tmr_maxa[1] <= wr_val;
                        7'h2E: tmr_maxb[1] <= wr_val;
                        7'h2F: begin
                            logic [15:0] nc;
                            nc = (wr_val & ~16'h1FC0) | (tmr_con[1] & 16'h1FC0);
                            if (!wr_val[14]) nc[15] = tmr_con[1][15];
                            nc[14] = 1'b0;
                            if (!nc[1]) nc[12] = 1'b0;
                            tmr_con[1] <= nc;
                        end

                        // Timer 2
                        7'h30: tmr_cnt[2]  <= wr_val;
                        7'h31: tmr_maxa[2] <= wr_val;
                        7'h33: begin
                            logic [15:0] nc;
                            nc = (wr_val & ~16'h1FDE) | (tmr_con[2] & 16'h1FDE);
                            if (!wr_val[14]) nc[15] = tmr_con[2][15];
                            nc[14] = 1'b0;
                            nc[12] = 1'b0;
                            tmr_con[2] <= nc;
                        end

                        // Chip selects
                        7'h50: umcs <= wr_val | 16'hC038;
                        7'h51: lmcs <= (wr_val & 16'h3FFF) | 16'h0038;
                        7'h52: pacs <= wr_val | 16'h0038;
                        7'h53: mmcs <= wr_val | 16'h01F8;
                        7'h54: mpcs <= wr_val | 16'h8038;

                        // DMA 0
                        7'h60: begin dma_src[0][15:0]  <= wr_val;       dma_latency <= 4'd8; end
                        7'h61: begin dma_src[0][19:16] <= wr_val[3:0];  dma_latency <= 4'd8; end
                        7'h62: begin dma_dst[0][15:0]  <= wr_val;       dma_latency <= 4'd8; end
                        7'h63: begin dma_dst[0][19:16] <= wr_val[3:0];  dma_latency <= 4'd8; end
                        7'h64: begin dma_tc[0]         <= wr_val;       dma_latency <= 4'd8; end
                        7'h65: begin
                            logic [15:0] dc;
                            dc = wr_val;
                            if (!wr_val[2]) dc[1] = dma_con[0][1]; // CHG guards ST_STOP
                            dc[2] = 1'b0;
                            dma_con[0] <= dc;
                        end

                        // DMA 1
                        7'h68: begin dma_src[1][15:0]  <= wr_val;       dma_latency <= 4'd8; end
                        7'h69: begin dma_src[1][19:16] <= wr_val[3:0];  dma_latency <= 4'd8; end
                        7'h6A: begin dma_dst[1][15:0]  <= wr_val;       dma_latency <= 4'd8; end
                        7'h6B: begin dma_dst[1][19:16] <= wr_val[3:0];  dma_latency <= 4'd8; end
                        7'h6C: begin dma_tc[1]         <= wr_val;       dma_latency <= 4'd8; end
                        7'h6D: begin
                            logic [15:0] dc;
                            dc = wr_val;
                            if (!wr_val[2]) dc[1] = dma_con[1][1];
                            dc[2] = 1'b0;
                            dma_con[1] <= dc;
                        end

                        // Relocation register
                        7'h7F: relreg <= wr_val;

                        default: ;
                    endcase
                end
            end
        end
    end

endmodule
