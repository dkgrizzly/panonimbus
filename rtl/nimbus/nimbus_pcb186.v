// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — Intel 80186 Integrated Peripheral Control Block (PCB, $FF00-$FFFF)
// Includes Chip-Select Unit, 2.000 MHz Timers 0-2, Interrupt Control Unit (INT0 cascade + INT3),
// and full Hardware DMA Channel 0 ($FFC0-$FFCA) & Channel 1 ($FFD0-$FFDA).

`timescale 1ns / 1ps

module nimbus_pcb186 (
    input  wire        clk,             // 25.000 MHz Nimbus clock
    input  wire        rst_n,
    input  wire        tmr_tick_2mhz,   // Exact 2.000 MHz tick strobe (2/25 Bresenham)

    // 80186 CPU I/O port interface ($FF00-$FFFF)
    input  wire        io_rd,
    input  wire        io_wr,
    input  wire [7:0]  io_addr,
    input  wire [15:0] io_wr_data,
    output reg  [15:0] io_rd_data,

    // External Interrupt & DMA DRQ inputs
    input  wire        int0_req,        // Cascade external IRQ request
    input  wire [7:0]  int0_vec,        // Cascade external IRQ vector
    output wire        int0_ack,        // 1-cycle pulse on cpu_inta acknowledging INT0
    input  wire        int3_req,        // User 6522 VIA IRQ (vector 0x0F)
    input  wire        drq0,            // External DRQ0
    input  wire        drq1,            // External DRQ1 (WD2793 FDC / SASI HD)

    // CPU interrupt handshake
    output wire        cpu_intr,
    input  wire        cpu_inta,        // 1-cycle strobe when CPU_CE && INTA
    output reg  [7:0]  intr_vec,

    // Chip-select / memory map outputs
    output wire [9:0]  rom_base_a19_10, // A[19:10] >= rom_base_a19_10 maps 64 KB BIOS ROM
    output wire        esc_trap,        // RELREG[15] ET bit

    // Hardware DMA0 / DMA1 Master Request Interface
    output wire        dma_req,
    output wire        dma_ch,          // 0=DMA0, 1=DMA1
    output wire        dma_src_is_mem,  // 1=MEM, 0=IO
    output wire        dma_dst_is_mem,  // 1=MEM, 0=IO
    output wire        dma_word,        // 1=16-bit, 0=8-bit
    output wire [19:0] dma_src_addr,
    output wire [19:0] dma_dst_addr,
    input  wire        dma_ack,         // 1-cycle pulse when 1 DMA transfer completes
    input  wire        dma_ack_ch       // Channel (0=DMA0, 1=DMA1) latched at transfer start
);

    // -------------------------------------------------------------------------
    // Chip-Select & Relocation Registers
    // -------------------------------------------------------------------------
    reg [15:0] reg_umcs;
    reg [15:0] reg_lmcs;
    reg [15:0] reg_pacs;
    reg [15:0] reg_mmcs;
    reg [15:0] reg_mpcs;
    reg [15:0] reg_relreg;

    assign rom_base_a19_10 = reg_umcs[15:6];
    assign esc_trap        = reg_relreg[15];

    // -------------------------------------------------------------------------
    // Programmable Timers 0, 1, 2 (2.000 MHz internal prescale)
    // -------------------------------------------------------------------------
    reg [15:0] t0_cnt, t0_cmpa, t0_cmpb, t0_con;
    reg [15:0] t1_cnt, t1_cmpa, t1_cmpb, t1_con;
    reg [15:0] t2_cnt, t2_cmpa, t2_con;
    reg        t0_use_b, t1_use_b;

    wire [15:0] t0_max = t0_use_b ? t0_cmpb : t0_cmpa;
    wire [15:0] t1_max = t1_use_b ? t1_cmpb : t1_cmpa;
    wire t0_hit = (t0_max == 16'd0) ? (t0_cnt == 16'hFFFF) : ((t0_cnt + 16'd1) >= t0_max);
    wire t1_hit = (t1_max == 16'd0) ? (t1_cnt == 16'hFFFF) : ((t1_cnt + 16'd1) >= t1_max);
    wire t2_hit = (t2_cmpa == 16'd0) ? (t2_cnt == 16'hFFFF) : ((t2_cnt + 16'd1) >= t2_cmpa);
    wire t2_mc_pulse = tmr_tick_2mhz && t2_con[15] && t2_hit;
    wire t0_step_en  = t0_con[3] ? t2_mc_pulse : tmr_tick_2mhz;
    wire t1_step_en  = t1_con[3] ? t2_mc_pulse : tmr_tick_2mhz;

    // -------------------------------------------------------------------------
    // Interrupt Control Unit ($FF22-$FF3E)
    // -------------------------------------------------------------------------
    reg [15:0] icu_imask;
    reg [15:0] icu_primsk;
    reg [15:0] icu_inserv;
    reg [15:0] icu_reqst;
    reg [15:0] icu_tcucon;
    reg [15:0] icu_dma0con;
    reg [15:0] icu_dma1con;
    reg [15:0] icu_int0con;
    reg [15:0] icu_int1con;
    reg [15:0] icu_int2con;
    reg [15:0] icu_int3con;

    reg t0_req_irq, t1_req_irq, t2_req_irq;
    reg d0_tc_irq, d1_tc_irq;

    wire req_tmr  = t0_req_irq || t1_req_irq || t2_req_irq;
    wire req_dma0 = d0_tc_irq;
    wire req_dma1 = d1_tc_irq;
    wire req_int0 = int0_req;
    wire req_int3 = int3_req;

    wire en_tmr  = req_tmr  && !icu_tcucon[3]  && !icu_imask[0] && !icu_inserv[0];
    wire en_dma0 = req_dma0 && !icu_dma0con[3] && !icu_imask[2] && !icu_inserv[2];
    wire en_dma1 = req_dma1 && !icu_dma1con[3] && !icu_imask[3] && !icu_inserv[3];
    wire en_int0 = req_int0 && !icu_int0con[3] && !icu_imask[4] && !icu_inserv[4];
    wire en_int3 = req_int3 && !icu_int3con[3] && !icu_imask[7] && !icu_inserv[7];

    wire poll_ack = io_rd && ({io_addr[7:1], 1'b0} == 8'h24) && !cpu_inta && cpu_intr;
    assign cpu_intr = en_int0 || en_dma1 || en_dma0 || en_tmr || en_int3;
    assign int0_ack = (cpu_inta || (io_rd && ({io_addr[7:1], 1'b0} == 8'h24))) && en_int0;

    always @(*) begin
        if (en_int0)      intr_vec = int0_vec;
        else if (en_dma1) intr_vec = 8'h0B;
        else if (en_dma0) intr_vec = 8'h0A;
        else if (en_tmr)  intr_vec = t0_req_irq ? 8'h08 : (t1_req_irq ? 8'h12 : 8'h13);
        else if (en_int3) intr_vec = 8'h0F;
        else              intr_vec = 8'h0C;
    end

    // -------------------------------------------------------------------------
    // Hardware DMA Channels 0 ($FFC0) & 1 ($FFD0)
    // -------------------------------------------------------------------------
    reg [19:0] d0_src, d0_dst;
    reg [15:0] d0_tc,  d0_con;
    reg [19:0] d1_src, d1_dst;
    reg [15:0] d1_tc,  d1_con;
    reg        d0_tmr_req, d1_tmr_req;

    wire d0_sync_ok = (d0_con[7:6] == 2'b00) || (d0_con[4] ? d0_tmr_req : drq0);
    wire d1_sync_ok = (d1_con[7:6] == 2'b00) || (d1_con[4] ? d1_tmr_req : drq1);
    wire d0_req     = d0_con[1] && d0_sync_ok;
    wire d1_req     = d1_con[1] && d1_sync_ok;

    // DMA1 takes priority over DMA0 unless DMA0 has P=1 and DMA1 has P=0
    wire sel_d1 = d1_req && (!d0_req || !(d0_con[5] && !d1_con[5]));

    assign dma_req        = d0_req || d1_req;
    assign dma_ch         = sel_d1;
    assign dma_dst_is_mem = sel_d1 ? d1_con[15] : d0_con[15];
    assign dma_src_is_mem = sel_d1 ? d1_con[12] : d0_con[12];
    assign dma_word       = sel_d1 ? d1_con[0]  : d0_con[0];
    assign dma_src_addr   = sel_d1 ? d1_src     : d0_src;
    assign dma_dst_addr   = sel_d1 ? d1_dst     : d0_dst;

    wire [19:0] d0_step = d0_con[0] ? 20'd2 : 20'd1;
    wire [19:0] d1_step = d1_con[0] ? 20'd2 : 20'd1;

    // -------------------------------------------------------------------------
    // Read Mux
    // -------------------------------------------------------------------------
    always @(*) begin
        case ({io_addr[7:1], 1'b0})
            8'h24: io_rd_data = {((|icu_inserv) || cpu_intr), 7'd0, intr_vec};
            8'h26: io_rd_data = {cpu_intr, 7'd0, intr_vec};
            8'h28: io_rd_data = icu_imask;
            8'h2A: io_rd_data = icu_primsk;
            8'h2C: io_rd_data = icu_inserv;
            8'h2E: io_rd_data = icu_reqst | {8'd0, req_int3, 2'b00, req_int0, req_dma1, req_dma0, 1'b0, req_tmr};
            8'h30: io_rd_data = {13'd0, t2_req_irq, t1_req_irq, t0_req_irq};
            8'h32: io_rd_data = icu_tcucon;
            8'h34: io_rd_data = icu_dma0con;
            8'h36: io_rd_data = icu_dma1con;
            8'h38: io_rd_data = icu_int0con;
            8'h3A: io_rd_data = icu_int1con;
            8'h3C: io_rd_data = icu_int2con;
            8'h3E: io_rd_data = icu_int3con;

            8'h50: io_rd_data = t0_cnt;
            8'h52: io_rd_data = t0_cmpa;
            8'h54: io_rd_data = t0_cmpb;
            8'h56: io_rd_data = t0_con;
            8'h58: io_rd_data = t1_cnt;
            8'h5A: io_rd_data = t1_cmpa;
            8'h5C: io_rd_data = t1_cmpb;
            8'h5E: io_rd_data = t1_con;
            8'h60: io_rd_data = t2_cnt;
            8'h62: io_rd_data = t2_cmpa;
            8'h66: io_rd_data = t2_con;

            8'hA0: io_rd_data = reg_umcs;
            8'hA2: io_rd_data = reg_lmcs;
            8'hA4: io_rd_data = reg_pacs;
            8'hA6: io_rd_data = reg_mmcs;
            8'hA8: io_rd_data = reg_mpcs;

            8'hC0: io_rd_data = d0_src[15:0];
            8'hC2: io_rd_data = {12'd0, d0_src[19:16]};
            8'hC4: io_rd_data = d0_dst[15:0];
            8'hC6: io_rd_data = {12'd0, d0_dst[19:16]};
            8'hC8: io_rd_data = d0_tc;
            8'hCA: io_rd_data = d0_con;

            8'hD0: io_rd_data = d1_src[15:0];
            8'hD2: io_rd_data = {12'd0, d1_src[19:16]};
            8'hD4: io_rd_data = d1_dst[15:0];
            8'hD6: io_rd_data = {12'd0, d1_dst[19:16]};
            8'hD8: io_rd_data = d1_tc;
            8'hDA: io_rd_data = d1_con;

            8'hFE: io_rd_data = reg_relreg;
            default: io_rd_data = 16'h0000;
        endcase
    end

    // -------------------------------------------------------------------------
    // Sequential State Update
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_umcs    <= 16'hFFC0;
            reg_lmcs    <= 16'h0000;
            reg_pacs    <= 16'h0000;
            reg_mmcs    <= 16'h0000;
            reg_mpcs    <= 16'h0000;
            reg_relreg  <= 16'h20FF;

            t0_cnt      <= 16'd0; t0_cmpa <= 16'd0; t0_cmpb <= 16'd0; t0_con <= 16'd0; t0_use_b <= 1'b0;
            t1_cnt      <= 16'd0; t1_cmpa <= 16'd0; t1_cmpb <= 16'd0; t1_con <= 16'd0; t1_use_b <= 1'b0;
            t2_cnt      <= 16'd0; t2_cmpa <= 16'd0;                   t2_con <= 16'd0;

            icu_imask   <= 16'h00FD;
            icu_primsk  <= 16'h0007;
            icu_inserv  <= 16'h0000;
            icu_reqst   <= 16'h0000;
            icu_tcucon  <= 16'h0008;
            icu_dma0con <= 16'h0008;
            icu_dma1con <= 16'h0008;
            icu_int0con <= 16'h0008;
            icu_int1con <= 16'h0008;
            icu_int2con <= 16'h0008;
            icu_int3con <= 16'h0008;

            t0_req_irq  <= 1'b0;
            t1_req_irq  <= 1'b0;
            t2_req_irq  <= 1'b0;
            d0_tc_irq   <= 1'b0;
            d1_tc_irq   <= 1'b0;

            d0_src      <= 20'd0; d0_dst <= 20'd0; d0_tc <= 16'd0; d0_con <= 16'd0; d0_tmr_req <= 1'b0;
            d1_src      <= 20'd0; d1_dst <= 20'd0; d1_tc <= 16'd0; d1_con <= 16'd0; d1_tmr_req <= 1'b0;
        end else begin
            // Timers 0, 1, 2
            if (t0_step_en && t0_con[15]) begin
                if (t0_hit) begin
                    t0_cnt    <= 16'd0;
                    t0_con[5] <= 1'b1;
                    if (t0_con[13]) t0_req_irq <= 1'b1;
                    if (t0_con[1])  t0_use_b <= ~t0_use_b;
                    if (!t0_con[0] && (!t0_con[1] || t0_use_b)) t0_con[15] <= 1'b0;
                end else begin
                    t0_cnt <= t0_cnt + 16'd1;
                end
            end

            if (t1_step_en && t1_con[15]) begin
                if (t1_hit) begin
                    t1_cnt    <= 16'd0;
                    t1_con[5] <= 1'b1;
                    if (t1_con[13]) t1_req_irq <= 1'b1;
                    if (t1_con[1])  t1_use_b <= ~t1_use_b;
                    if (!t1_con[0] && (!t1_con[1] || t1_use_b)) t1_con[15] <= 1'b0;
                end else begin
                    t1_cnt <= t1_cnt + 16'd1;
                end
            end

            if (tmr_tick_2mhz && t2_con[15]) begin
                if (t2_hit) begin
                    t2_cnt    <= 16'd0;
                    t2_con[5] <= 1'b1;
                    if (t2_con[13]) t2_req_irq <= 1'b1;
                    if (!t2_con[0]) t2_con[15] <= 1'b0;
                    if (d0_con[1] && d0_con[4]) d0_tmr_req <= 1'b1;
                    if (d1_con[1] && d1_con[4]) d1_tmr_req <= 1'b1;
                end else begin
                    t2_cnt <= t2_cnt + 16'd1;
                end
            end

            // Acknowledge CPU INTA or Poll Register ($FF24) read.
            if (cpu_inta || poll_ack) begin
                if (en_int0) begin
                    icu_inserv[4] <= 1'b1;
                end else if (en_dma1) begin
                    icu_inserv[3] <= 1'b1;
                    d1_tc_irq     <= 1'b0;
                end else if (en_dma0) begin
                    icu_inserv[2] <= 1'b1;
                    d0_tc_irq     <= 1'b0;
                end else if (en_tmr) begin
                    icu_inserv[0] <= 1'b1;
                    if (t0_req_irq)      t0_req_irq <= 1'b0;
                    else if (t1_req_irq) t1_req_irq <= 1'b0;
                    else                 t2_req_irq <= 1'b0;
                end else if (en_int3) begin
                    icu_inserv[7] <= 1'b1;
                end
            end

            // DMA0 / DMA1 transfer completion update (use latched channel, not live DRQ)
            if (dma_ack) begin
                if (!dma_ack_ch) begin
                    d0_tmr_req <= 1'b0;
                    case (d0_con[11:10])
                        2'b01: d0_src <= d0_src + d0_step;
                        2'b10: d0_src <= d0_src - d0_step;
                        default: ;
                    endcase
                    case (d0_con[14:13])
                        2'b01: d0_dst <= d0_dst + d0_step;
                        2'b10: d0_dst <= d0_dst - d0_step;
                        default: ;
                    endcase
                    d0_tc <= d0_tc - 16'd1;
                    if (d0_tc == 16'd1) begin
                        if (d0_con[9]) d0_con[1] <= 1'b0; // TC stop (bit 9)
                        if (d0_con[8]) d0_tc_irq <= 1'b1; // INT on TC (bit 8)
                    end
                end else begin
                    d1_tmr_req <= 1'b0;
                    case (d1_con[11:10])
                        2'b01: d1_src <= d1_src + d1_step;
                        2'b10: d1_src <= d1_src - d1_step;
                        default: ;
                    endcase
                    case (d1_con[14:13])
                        2'b01: d1_dst <= d1_dst + d1_step;
                        2'b10: d1_dst <= d1_dst - d1_step;
                        default: ;
                    endcase
                    d1_tc <= d1_tc - 16'd1;
                    if (d1_tc == 16'd1) begin
                        if (d1_con[9]) d1_con[1] <= 1'b0; // TC stop (bit 9)
                        if (d1_con[8]) d1_tc_irq <= 1'b1; // INT on TC (bit 8)
                    end
                end
            end

            // CPU I/O writes
            if (io_wr) begin
                case ({io_addr[7:1], 1'b0})
                    8'h22: begin // EOI
                        if (io_wr_data[15]) begin
                            if (icu_inserv[4])      icu_inserv[4] <= 1'b0;
                            else if (icu_inserv[3]) icu_inserv[3] <= 1'b0;
                            else if (icu_inserv[2]) icu_inserv[2] <= 1'b0;
                            else if (icu_inserv[0]) icu_inserv[0] <= 1'b0;
                            else if (icu_inserv[7]) icu_inserv[7] <= 1'b0;
                        end else begin
                            case (io_wr_data[4:0])
                                5'h08, 5'h12, 5'h13: icu_inserv[0] <= 1'b0;
                                5'h0A: begin icu_inserv[2] <= 1'b0; d0_tc_irq <= 1'b0; end
                                5'h0B: begin icu_inserv[3] <= 1'b0; d1_tc_irq <= 1'b0; end
                                5'h0C: icu_inserv[4] <= 1'b0;
                                5'h0F: icu_inserv[7] <= 1'b0;
                                default: icu_inserv <= 16'h0000;
                            endcase
                        end
                    end
                    8'h28: icu_imask   <= io_wr_data;
                    8'h2A: icu_primsk  <= io_wr_data;
                    8'h2C: icu_inserv  <= io_wr_data;
                    8'h2E: icu_reqst   <= io_wr_data;
                    8'h30: begin
                        t0_req_irq <= io_wr_data[0];
                        t1_req_irq <= io_wr_data[1];
                        t2_req_irq <= io_wr_data[2];
                    end
                    8'h32: begin icu_tcucon  <= io_wr_data; icu_imask[0] <= io_wr_data[3]; end
                    8'h34: begin icu_dma0con <= io_wr_data; icu_imask[2] <= io_wr_data[3]; end
                    8'h36: begin icu_dma1con <= io_wr_data; icu_imask[3] <= io_wr_data[3]; end
                    8'h38: begin icu_int0con <= io_wr_data; icu_imask[4] <= io_wr_data[3]; end
                    8'h3A: begin icu_int1con <= io_wr_data; icu_imask[5] <= io_wr_data[3]; end
                    8'h3C: begin icu_int2con <= io_wr_data; icu_imask[6] <= io_wr_data[3]; end
                    8'h3E: begin icu_int3con <= io_wr_data; icu_imask[7] <= io_wr_data[3]; end

                    8'h50: t0_cnt  <= io_wr_data;
                    8'h52: t0_cmpa <= io_wr_data;
                    8'h54: t0_cmpb <= io_wr_data;
                    8'h56: begin
                        t0_con[13:0] <= io_wr_data[13:0];
                        if (io_wr_data[14]) t0_con[15] <= io_wr_data[15];
                    end
                    8'h58: t1_cnt  <= io_wr_data;
                    8'h5A: t1_cmpa <= io_wr_data;
                    8'h5C: t1_cmpb <= io_wr_data;
                    8'h5E: begin
                        t1_con[13:0] <= io_wr_data[13:0];
                        if (io_wr_data[14]) t1_con[15] <= io_wr_data[15];
                    end
                    8'h60: t2_cnt  <= io_wr_data;
                    8'h62: t2_cmpa <= io_wr_data;
                    8'h66: begin
                        t2_con[13:0] <= io_wr_data[13:0];
                        if (io_wr_data[14]) t2_con[15] <= io_wr_data[15];
                    end

                    8'hA0: reg_umcs   <= io_wr_data;
                    8'hA2: reg_lmcs   <= io_wr_data;
                    8'hA4: reg_pacs   <= io_wr_data;
                    8'hA6: reg_mmcs   <= io_wr_data;
                    8'hA8: reg_mpcs   <= io_wr_data;

                    8'hC0: d0_src[15:0]  <= io_wr_data;
                    8'hC2: d0_src[19:16] <= io_wr_data[3:0];
                    8'hC4: d0_dst[15:0]  <= io_wr_data;
                    8'hC6: d0_dst[19:16] <= io_wr_data[3:0];
                    8'hC8: d0_tc         <= io_wr_data;
                    8'hCA: begin
                        d0_con[15:3] <= io_wr_data[15:3];
                        d0_con[0]    <= io_wr_data[0];
                        if (io_wr_data[2]) d0_con[1] <= io_wr_data[1];
                    end

                    8'hD0: d1_src[15:0]  <= io_wr_data;
                    8'hD2: d1_src[19:16] <= io_wr_data[3:0];
                    8'hD4: d1_dst[15:0]  <= io_wr_data;
                    8'hD6: d1_dst[19:16] <= io_wr_data[3:0];
                    8'hD8: d1_tc         <= io_wr_data;
                    8'hDA: begin
                        d1_con[15:3] <= io_wr_data[15:3];
                        d1_con[0]    <= io_wr_data[0];
                        if (io_wr_data[2]) d1_con[1] <= io_wr_data[1];
                    end

                    8'hFE: reg_relreg <= io_wr_data;
                    default: ;
                endcase
            end

            if (io_rd) begin end
        end
    end
endmodule
