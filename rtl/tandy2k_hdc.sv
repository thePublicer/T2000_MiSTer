//============================================================================
//  Tandy 2000HD - MiSTer FPGA Core
//  WD1010 / WD1100-11 Hard Disk Controller (I/O 0x026C, 0x0270-0x027F)
//
//  Matches MAME tandy2k_hdc.cpp:
//    0x026C (RW) : Controller master reset
//    0x0270 (RW) : Sector buffer data port (512 bytes, auto-incrementing ptr)
//    0x0272 (R/W): Error register (R) / Write Precomp (W)
//    0x0274 (RW) : Sector Count
//    0x0276 (RW) : Sector Number (1-based)
//    0x0278 (RW) : Cylinder Low
//    0x027A (RW) : Cylinder High
//    0x027C (RW) : Size / Drive / Head (SDH)
//    0x027E (R/W): Status (R, clears INTRQ) / Command (W)
//
//  Interrupt: INTRQ -> PIC0 IR6 (HDCINT06)
//  DMA:       BDRQ  -> busdmarq[3]
//  Storage:   MiSTer hps_io virtual drive 2 (512-byte sectors)
//  Default geometry: Tandon TM502 (306 cyls x 4 heads x 17 spt = 10 MB)
//============================================================================

`default_nettype none

module tandy2k_hdc (
    input  logic        clk,
    input  logic        reset,
    input  logic        hdc_en,         // OSD enable for Tandy 2000HD

    // Host register bus (1-clk strobes)
    input  logic        reset_strobe,   // 0x026C read or write
    input  logic        cs_rd,          // 0x0270-0x027E read
    input  logic        cs_wr,          // 0x0270-0x027E write
    input  logic [2:0]  addr,           // reg 0..7 (A[3:1])
    input  logic [7:0]  wdata,
    output logic [7:0]  rdata,

    // Interrupt & DMA
    output logic        hdc_int,        // -> PIC0 IR6
    output logic        hdc_bdrq,       // -> busdmarq[3]
    output logic        hd_led,

    // MiSTer hps_io virtual disk 2 (BLKSZ=2 = 512 B sectors)
    input  logic        img_mounted,
    input  logic        img_readonly,
    input  logic [63:0] img_size,
    output logic [31:0] sd_lba,
    output logic        sd_rd,
    output logic        sd_wr,
    input  logic        sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din,
    input  logic        sd_buff_wr
);

    // 512-byte sector buffer (BRAM)
    logic [7:0] sec_buf [0:511];
    logic [8:0] buf_ptr;
    logic [7:0] buf_rd_q;
    logic [7:0] sd_din_q;

    logic       buf_host_wr;
    assign buf_host_wr = cs_wr && (addr == 3'd0);

    always_ff @(posedge clk) begin
        if (sd_ack && sd_buff_wr)
            sec_buf[sd_buff_addr] <= sd_buff_dout;
        else if (buf_host_wr)
            sec_buf[buf_ptr] <= wdata;
        buf_rd_q <= sec_buf[buf_ptr];
    end

    always_ff @(posedge clk) begin
        sd_din_q <= sec_buf[sd_buff_addr];
    end
    assign sd_buff_din = sd_din_q;

    // Drive geometry & mount status (persists across CPU/OSD reset)
    logic        mounted   = 1'b0;
    logic        readonly  = 1'b0;
    logic [15:0] max_cyls  = 16'd306;
    logic [3:0]  num_heads = 4'd4;
    logic [5:0]  spt       = 6'd17;

    // WD1010 Task File registers
    logic [7:0]  reg_err;
    logic [7:0]  reg_precomp;
    logic [7:0]  reg_seccnt;
    logic [7:0]  reg_secnum;
    logic [7:0]  reg_cyllo;
    logic [7:0]  reg_cylhi;
    logic [7:0]  reg_sdh;

    // Status bits: [7]=BUSY, [6]=DRDY, [5]=WF, [4]=SC, [3]=DRQ, [1]=CIP, [0]=ERR
    logic        st_busy;
    logic        st_drdy;
    logic        st_sc;
    logic        st_drq;
    logic        st_err;
    logic        intrq;

    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_SD_RD    = 3'd1,
        ST_HOST_RD  = 3'd2,
        ST_HOST_WR  = 3'd3,
        ST_SD_WR    = 3'd4,
        ST_FMT_WR   = 3'd5
    } hdc_state_t;

    hdc_state_t  state;
    logic        multi_sec;

    wire [1:0]  sel_drive = reg_sdh[4:3];
    wire [2:0]  sel_head  = reg_sdh[2:0];
    wire [15:0] sel_cyl   = {reg_cylhi, reg_cyllo};
    wire        drv_ready = hdc_en && mounted && (sel_drive == 2'd0);
    wire        id_valid  = (sel_cyl < max_cyls) && ({1'b0, sel_head} < num_heads);

    // Compute LBA = ((cyl * num_heads) + head) * spt + (secnum - 1)
    wire [31:0] cur_lba = (({16'd0, sel_cyl} * {28'd0, num_heads}) + {29'd0, sel_head}) * {26'd0, spt}
                        + {24'd0, (reg_secnum > 8'd0) ? (reg_secnum - 8'd1) : 8'd0};

    assign sd_lba   = cur_lba;
    assign hdc_int  = intrq && hdc_en;
    assign hdc_bdrq = st_drq && hdc_en;
    assign hd_led   = (state != ST_IDLE);

    // Status register byte
    wire [7:0] status_byte = {
        st_busy,
        drv_ready && st_drdy,
        1'b0,
        st_sc,
        st_drq,
        1'b0,
        1'b0,
        st_err
    };

    // Combinational readback
    always_comb begin
        if (!hdc_en) begin
            rdata = 8'hFF;
        end else begin
            case (addr)
                3'd0: rdata = buf_rd_q;
                3'd1: rdata = reg_err;
                3'd2: rdata = reg_seccnt;
                3'd3: rdata = reg_secnum;
                3'd4: rdata = reg_cyllo;
                3'd5: rdata = reg_cylhi;
                3'd6: rdata = reg_sdh;
                3'd7: rdata = status_byte;
            endcase
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_hdc;
    assign unused_hdc = reg_precomp[0] | max_cyls[0];
    /* verilator lint_on UNUSEDSIGNAL */

    // Mount / unmount virtual hard disk (persists across CPU/OSD reset)
    always_ff @(posedge clk) begin
        if (img_mounted) begin
            if (img_size == 64'd0) begin
                mounted <= 1'b0;
            end else begin
                mounted  <= 1'b1;
                readonly <= img_readonly;
                // Tandon TM502 (10 MB = 306x4x17) or 20 MB (615x4x17)
                if (img_size > 64'd12000000) begin
                    max_cyls  <= 16'd615;
                    num_heads <= 4'd4;
                    spt       <= 6'd17;
                end else begin
                    max_cyls  <= 16'd306;
                    num_heads <= 4'd4;
                    spt       <= 6'd17;
                end
            end
        end
    end

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            buf_ptr     <= 9'd0;
            reg_err     <= 8'h00;
            reg_precomp <= 8'h00;
            reg_seccnt  <= 8'h01;
            reg_secnum  <= 8'h01;
            reg_cyllo   <= 8'h00;
            reg_cylhi   <= 8'h00;
            reg_sdh     <= 8'h20;
            st_busy     <= 1'b0;
            st_drdy     <= 1'b1;
            st_sc       <= 1'b1;
            st_drq      <= 1'b0;
            st_err      <= 1'b0;
            intrq       <= 1'b0;
            state       <= ST_IDLE;
            multi_sec   <= 1'b0;
            sd_rd       <= 1'b0;
            sd_wr       <= 1'b0;
        end else begin
            // Master reset strobe (0x026C)
            // Resets SDH to Drive 0, Head 0, 512B (matches MAME wd1010/tandy2k_hdc mr_w)
            if (reset_strobe) begin
                buf_ptr   <= 9'd0;
                reg_err   <= 8'h00;
                reg_sdh   <= 8'h20;
                st_busy   <= 1'b0;
                st_drdy   <= 1'b1;
                st_sc     <= 1'b1;
                st_drq    <= 1'b0;
                st_err    <= 1'b0;
                intrq     <= 1'b0;
                state     <= ST_IDLE;
                multi_sec <= 1'b0;
                sd_rd     <= 1'b0;
                sd_wr     <= 1'b0;
            end else begin
                // SD card handshakes
                case (state)
                    ST_SD_RD: begin
                        if (sd_ack) begin
                            sd_rd <= 1'b0;
                        end else if (!sd_rd) begin
                            // SD read complete -> sector ready for host/DMA
                            buf_ptr <= 9'd0;
                            st_busy <= 1'b0;
                            st_drq  <= 1'b1;
                            intrq   <= 1'b1;
                            state   <= ST_HOST_RD;
                        end
                    end

                    ST_SD_WR: begin
                        if (sd_ack) begin
                            sd_wr <= 1'b0;
                        end else if (!sd_wr) begin
                            // SD write complete
                            if (multi_sec && (reg_seccnt != 8'd1)) begin
                                reg_seccnt <= reg_seccnt - 8'd1;
                                if (reg_secnum >= {2'b00, spt}) begin
                                    reg_secnum <= 8'd1;
                                    if ({1'b0, sel_head} + 4'd1 >= num_heads) begin
                                        reg_sdh[2:0] <= 3'd0;
                                        {reg_cylhi, reg_cyllo} <= sel_cyl + 16'd1;
                                    end else begin
                                        reg_sdh[2:0] <= sel_head + 3'd1;
                                    end
                                end else begin
                                    reg_secnum <= reg_secnum + 8'd1;
                                end
                                buf_ptr <= 9'd0;
                                st_busy <= 1'b0;
                                st_drq  <= 1'b1;
                                state   <= ST_HOST_WR;
                            end else begin
                                reg_seccnt <= 8'd0;
                                st_busy    <= 1'b0;
                                st_drq     <= 1'b0;
                                intrq      <= 1'b1;
                                state      <= ST_IDLE;
                            end
                        end
                    end

                    default: ;
                endcase

                // Host register reads
                if (cs_rd && hdc_en) begin
                    case (addr)
                        3'd0: begin
                            // Sector buffer read
                            if (buf_ptr == 9'd511) begin
                                buf_ptr <= 9'd0;
                                if (state == ST_HOST_RD) begin
                                    st_drq <= 1'b0;
                                    if (multi_sec && (reg_seccnt != 8'd1)) begin
                                        reg_seccnt <= reg_seccnt - 8'd1;
                                        if (reg_secnum >= {2'b00, spt}) begin
                                            reg_secnum <= 8'd1;
                                            if ({1'b0, sel_head} + 4'd1 >= num_heads) begin
                                                reg_sdh[2:0] <= 3'd0;
                                                {reg_cylhi, reg_cyllo} <= sel_cyl + 16'd1;
                                            end else begin
                                                reg_sdh[2:0] <= sel_head + 3'd1;
                                            end
                                        end else begin
                                            reg_secnum <= reg_secnum + 8'd1;
                                        end
                                        st_busy <= 1'b1;
                                        sd_rd   <= 1'b1;
                                        state   <= ST_SD_RD;
                                    end else begin
                                        reg_seccnt <= 8'd0;
                                        state      <= ST_IDLE;
                                    end
                                end
                            end else begin
                                buf_ptr <= buf_ptr + 9'd1;
                            end
                        end
                        3'd7: begin
                            // Reading status clears INTRQ
                            intrq <= 1'b0;
                        end
                        default: ;
                    endcase
                end

                // Host register writes
                if (cs_wr && hdc_en) begin
                    case (addr)
                        3'd0: begin
                            // Sector buffer write
                            if (buf_ptr == 9'd511) begin
                                buf_ptr <= 9'd0;
                                if (state == ST_HOST_WR) begin
                                    st_drq  <= 1'b0;
                                    st_busy <= 1'b1;
                                    sd_wr   <= 1'b1;
                                    state   <= ST_SD_WR;
                                end else if (state == ST_FMT_WR) begin
                                    // Write Format interleave table received
                                    reg_seccnt <= 8'd0;
                                    st_drq     <= 1'b0;
                                    st_busy    <= 1'b0;
                                    st_sc      <= 1'b1;
                                    intrq      <= 1'b1;
                                    state      <= ST_IDLE;
                                end
                            end else begin
                                buf_ptr <= buf_ptr + 9'd1;
                            end
                        end
                        3'd1: reg_precomp <= wdata;
                        3'd2: reg_seccnt  <= wdata;
                        3'd3: reg_secnum  <= wdata;
                        3'd4: reg_cyllo   <= wdata;
                        3'd5: reg_cylhi   <= wdata;
                        3'd6: reg_sdh     <= wdata;
                        3'd7: begin
                            // WD1010 Command Register
                            buf_ptr <= 9'd0;
                            st_err  <= 1'b0;
                            reg_err <= 8'h00;
                            intrq   <= 1'b0;

                            if (!drv_ready) begin
                                // Selected drive not ready -> Abort (matches MAME wd1010.cpp)
                                st_busy <= 1'b0;
                                st_drq  <= 1'b0;
                                st_err  <= 1'b1;
                                reg_err <= 8'h04; // Aborted command
                                intrq   <= 1'b1;
                                state   <= ST_IDLE;
                            end else begin
                                case (wdata[7:4])
                                    4'h1: begin // Restore
                                        reg_cyllo <= 8'h00;
                                        reg_cylhi <= 8'h00;
                                        st_busy   <= 1'b0;
                                        st_drq    <= 1'b0;
                                        st_sc     <= 1'b1;
                                        intrq     <= 1'b1;
                                        state     <= ST_IDLE;
                                    end
                                    4'h7: begin // Seek
                                        st_busy <= 1'b0;
                                        st_drq  <= 1'b0;
                                        st_sc   <= 1'b1;
                                        intrq   <= 1'b1;
                                        state   <= ST_IDLE;
                                    end
                                    4'h2: begin // Read Sector
                                        if (!id_valid) begin
                                            st_err  <= 1'b1;
                                            reg_err <= 8'h10; // ID not found
                                            intrq   <= 1'b1;
                                            state   <= ST_IDLE;
                                        end else begin
                                            multi_sec <= wdata[2];
                                            st_busy   <= 1'b1;
                                            st_drq    <= 1'b0;
                                            sd_rd     <= 1'b1;
                                            state     <= ST_SD_RD;
                                        end
                                    end
                                    4'h3: begin // Write Sector
                                        if (readonly) begin
                                            st_err  <= 1'b1;
                                            reg_err <= 8'h04; // Aborted
                                            intrq   <= 1'b1;
                                            state   <= ST_IDLE;
                                        end else if (!id_valid) begin
                                            st_err  <= 1'b1;
                                            reg_err <= 8'h10; // ID not found
                                            intrq   <= 1'b1;
                                            state   <= ST_IDLE;
                                        end else begin
                                            multi_sec <= wdata[2];
                                            st_busy   <= 1'b0;
                                            st_drq    <= 1'b1;
                                            state     <= ST_HOST_WR;
                                        end
                                    end
                                    4'h4: begin // Scan ID
                                        st_busy <= 1'b0;
                                        st_drq  <= 1'b0;
                                        st_sc   <= 1'b1;
                                        intrq   <= 1'b1;
                                        state   <= ST_IDLE;
                                    end
                                    4'h5: begin // Write Format (expects 512-byte interleave table)
                                        if (readonly) begin
                                            st_err  <= 1'b1;
                                            reg_err <= 8'h04; // Aborted
                                            intrq   <= 1'b1;
                                            state   <= ST_IDLE;
                                        end else if (!id_valid) begin
                                            st_err  <= 1'b1;
                                            reg_err <= 8'h10; // ID not found
                                            intrq   <= 1'b1;
                                            state   <= ST_IDLE;
                                        end else begin
                                            st_busy <= 1'b0;
                                            st_drq  <= 1'b1;
                                            state   <= ST_FMT_WR;
                                        end
                                    end
                                    default: begin
                                        st_err  <= 1'b1;
                                        reg_err <= 8'h04;
                                        intrq   <= 1'b1;
                                        state   <= ST_IDLE;
                                    end
                                endcase
                            end
                        end
                    endcase
                end
            end
        end
    end

endmodule
