// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — Mostly-RTL RM Nimbus PC-186 Core Subsystem (clk_25 = 25.000 MHz)
// Integrates Next186 80186 + BIU, nimbus_pcb186 (with HW DMA0/1), nimbus_mmu_mem,
// nimbus_irq_ctrl ($0092), nimbus_ipc ($00C0/$00C2 + NVRAM), nimbus_sio ($00F0-$00F7),
// and external I/O hooks for M2 Video Gate Array and M3 Audio/Storage/Mouse/VIA.

`timescale 1ns / 1ps

module nimbus_core #(
    parameter integer BIOS_IN_EXT  = 0,
    parameter integer L1_ADDR_BITS = 12,
    parameter integer CLK_DIV3     = 0  // 0 = 25 MHz (G2), 1 = 16.667 MHz (50/3 MHz, G1)
) (
    input  wire        clk,             // 25.000 MHz synchronous Nimbus clock
    input  wire        rst_n,
    input  wire        cpu_hold_rst,    // Hazard3 holds 80186 in reset while loading BIOS
    input  wire        pace_8mhz_en,    // 1 = exact 8.000 MHz Bresenham CE, 0 = 25 MHz Turbo
    input  wire        ram_1536k_en,
    input  wire        fpu_en,          // 1 = Intercept ESC (0xD8-0xDF) to Hazard3 8087 engine

    // Hazard3 BIOS ROM BRAM Loader
    input  wire        host_rom_en,
    input  wire        host_rom_wr,
    input  wire [13:0] host_rom_addr,
    input  wire [31:0] host_rom_wdata,
    output wire [31:0] host_rom_rdata,

    // Hazard3 NVRAM Persistence Port
    input  wire        host_nv_wr,
    input  wire [3:0]  host_nv_addr,
    input  wire [15:0] host_nv_wdata,
    output wire [15:0] host_nv_rdata,
    input  wire        host_dirty_clr,
    output wire        nvram_dirty,

    // Host SIO Channel A (Keyboard) & Channel B (Serial/Ethernet Bridge)
    input  wire        cha_rx_push,
    input  wire        cha_rx_fire_irq,
    input  wire [7:0]  cha_rx_data,
    output wire        cha_rx_full,
    input  wire        chb_rx_push,
    input  wire [7:0]  chb_rx_data,
    output wire        chb_rx_full,
    input  wire        chb_tx_pop,
    output wire [7:0]  chb_tx_data,
    output wire        chb_tx_empty,

    // External RAM / DDR2 Master Port (clk domain)
    output wire        ext_req,
    output wire        ext_we,
    output wire [18:0] ext_dword_addr,
    output wire [31:0] ext_wdata,
    output wire [3:0]  ext_wstrb,
    input  wire [31:0] ext_rdata,
    input  wire        ext_done,

    // External Nimbus Peripheral I/O Bus (for M2 VGA & M3 PSG/FDC/SASI/Mouse/VIA)
    output wire        periph_io_rd_raw, // Ungated by periph_io_wait (for 0-loop sync BRAM reads)
    output wire        periph_io_rd,
    output wire        periph_io_wr,
    output wire        periph_io_word,
    output wire [15:0] periph_io_addr,
    output wire [15:0] periph_io_wdata,
    input  wire [15:0] periph_io_rdata,
    input  wire        periph_io_wait,

    // External Peripheral IRQ & DRQ Inputs (M3)
    input  wire        ext_disk_irq,
    input  wire        ext_mouse_irq_pulse,
    input  wire [7:0]  ext_mouse_irq_vec,
    input  wire        ext_via_int3,
    input  wire        ext_drq0,
    input  wire        ext_drq1,
    input  wire        ext_sync_nmi,

    // Hazard3 8087 FPU Coprocessor Handshake & L1 Cache Invalidation
    output reg         fpu_host_req,
    output reg  [7:0]  fpu_host_op,
    output reg  [7:0]  fpu_host_modrm,
    output reg  [19:0] fpu_host_ea,
    output reg         fpu_host_has_mem,
    output reg  [7:0]  fpu_host_mcu80,
    output reg  [15:0] fpu_host_cs,
    output reg  [15:0] fpu_host_ip,
    input  wire        fpu_host_done,
    input  wire        host_inv_en,
    input  wire [11:0] host_inv_idx,

    // Debug / Telemetry Outputs
    output wire [15:0] dbg_cs,
    output wire [15:0] dbg_ip,
    output wire        dbg_halt,
    output wire [7:0]  dbg_mcu80,
    output wire [7:0]  dbg_reg92,
    output wire [9:0]  dbg_umcs_base
);

    // Register cpu_hold_rst locally on clk_25 to isolate high-fanout reset from clk_50
    reg cpu_hold_rst_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) cpu_hold_rst_q <= 1'b1;
        else        cpu_hold_rst_q <= cpu_hold_rst;
    end
    wire cpu_rst_n = rst_n && !cpu_hold_rst_q;

    // -------------------------------------------------------------------------
    // Exact Bresenham Clock Dividers:
    //   CLK_DIV3=0 (25.000 MHz): 8.000 MHz = +8/25, 2.000 MHz = +2/25
    //   CLK_DIV3=1 (16.667 MHz): 8.000 MHz = +12/25, 2.000 MHz = +3/25
    localparam [4:0] PACE_STEP = (CLK_DIV3 != 0) ? 5'd12 : 5'd8;
    localparam [4:0] TMR2_STEP = (CLK_DIV3 != 0) ? 5'd3  : 5'd2;
    reg [4:0] pace_acc;
    reg       pace_ce;
    reg [4:0] tmr2_acc;
    reg       tmr_tick_2mhz;

    wire [5:0] pace_next = {1'b0, pace_acc} + {1'b0, PACE_STEP};
    wire [5:0] tmr2_next = {1'b0, tmr2_acc} + {1'b0, TMR2_STEP};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pace_acc      <= 5'd0;
            pace_ce       <= 1'b1;
            tmr2_acc      <= 5'd0;
            tmr_tick_2mhz <= 1'b0;
        end else begin
            if (pace_next >= 6'd25) begin
                pace_acc <= pace_next - 6'd25;
                pace_ce  <= 1'b1;
            end else begin
                pace_acc <= pace_next[4:0];
                pace_ce  <= 1'b0;
            end

            if (tmr2_next >= 6'd25) begin
                tmr2_acc      <= tmr2_next - 6'd25;
                tmr_tick_2mhz <= 1'b1;
            end else begin
                tmr2_acc      <= tmr2_next[4:0];
                tmr_tick_2mhz <= 1'b0;
            end
        end
    end

    // 8-cycle reset pulse inside Next186_CPU whenever cpu_rst_n deasserts
    reg [3:0] cpu_rst_cnt;
    wire      cpu_ce;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cpu_rst_cnt <= 4'd0;
        end else if (!cpu_rst_n) begin
            cpu_rst_cnt <= 4'd0;
        end else if (cpu_ce && !cpu_rst_cnt[3]) begin
            cpu_rst_cnt <= cpu_rst_cnt + 4'd1;
        end
    end
    wire cpu_in_reset = !cpu_rst_cnt[3];

    // -------------------------------------------------------------------------
    // Next186 CPU & 32-bit BIU
    // -------------------------------------------------------------------------
    wire [20:0] cpu_addr, cpu_iaddr;
    wire [15:0] cpu_dout, cpu_din, biu_cpu_dout;
    wire [47:0] cpu_instr;
    wire        cpu_mreq, cpu_iorq, cpu_inta, cpu_wr, cpu_word, cpu_lock_unused;
    wire        cpu_ifetch, cpu_flush, cpu_halt;
    wire [2:0]  cpu_isize;
    wire        pcb_intr, pcb_esc_trap;
    wire [7:0]  pcb_intr_vec;

    wire        biu_ce, biu_ce186, biu_ram_mreq, biu_ram_rd_unused, biu_ram_wr, biu_data_bound_unused;
    wire [31:0] biu_ram_din, biu_ram_dout;
    wire [18:0] biu_ram_addr;
    wire [3:0]  biu_ram_wmask;
    wire        cpu_fpu_req, cpu_fpu_has_mem;
    wire [7:0]  cpu_fpu_op, cpu_fpu_modrm;
    wire [19:0] cpu_fpu_ea;
    wire [15:0] cpu_fpu_cs, cpu_fpu_ip;

    assign cpu_ce   = biu_ce && biu_ce186;
    assign dbg_halt = cpu_halt;

    Next186_CPU u_cpu (
        .ADDR        (cpu_addr),
        .DIN         (cpu_din),
        .DOUT        (cpu_dout),
        .CLK         (clk),
        .CE          (cpu_ce),
        .INTR        (pcb_intr),
        .NMI         (1'b0),
        .SYNC_NMI    (ext_sync_nmi),
        .RST         (cpu_in_reset),
        .ESC_TRAP    (pcb_esc_trap),
        .FPU_EN      (fpu_en),
        .MREQ        (cpu_mreq),
        .IORQ        (cpu_iorq),
        .INTA        (cpu_inta),
        .WR          (cpu_wr),
        .WORD        (cpu_word),
        .LOCK        (cpu_lock_unused),
        .IADDR       (cpu_iaddr),
        .INSTR       (cpu_instr),
        .IFETCH      (cpu_ifetch),
        .FLUSH       (cpu_flush),
        .ISIZE       (cpu_isize),
        .HALT        (cpu_halt),
        .DBG_IP      (dbg_ip),
        .DBG_CS      (dbg_cs),
        .FPU_REQ     (cpu_fpu_req),
        .FPU_OP      (cpu_fpu_op),
        .FPU_MODRM   (cpu_fpu_modrm),
        .FPU_EA      (cpu_fpu_ea),
        .FPU_HAS_MEM (cpu_fpu_has_mem),
        .FPU_CS      (cpu_fpu_cs),
        .FPU_IP      (cpu_fpu_ip)
    );

    BIU186_32bSync_2T_DelayRead u_biu (
        .CLK        (clk),
        .INSTR      (cpu_instr),
        .ISIZE      (cpu_isize),
        .IFETCH     (cpu_ifetch),
        .FLUSH      (cpu_flush),
        .MREQ       (cpu_mreq && !cpu_in_reset),
        .WR         (cpu_wr && !cpu_in_reset),
        .WORD       (cpu_word),
        .ADDR       (cpu_addr),
        .IADDR      (cpu_iaddr),
        .CE186      (biu_ce186),
        .RAM_DIN    (biu_ram_din),
        .RAM_DOUT   (biu_ram_dout),
        .RAM_ADDR   (biu_ram_addr),
        .RAM_MREQ   (biu_ram_mreq),
        .RAM_WMASK  (biu_ram_wmask),
        .DOUT       (biu_cpu_dout),
        .DIN        (cpu_dout),
        .CE         (biu_ce),
        .data_bound (biu_data_bound_unused),
        .WSEL       ({~cpu_addr[0], cpu_addr[0]}),
        .RAM_RD     (biu_ram_rd_unused),
        .RAM_WR     (biu_ram_wr)
    );

    // -------------------------------------------------------------------------
    // Hardware DMA0 / DMA1 Bus Master FSM (Arbitrates Memory & I/O with CPU)
    // -------------------------------------------------------------------------
    wire        dma_req, dma_ch, dma_src_is_mem, dma_dst_is_mem, dma_word;
    wire [19:0] dma_src_addr, dma_dst_addr;
    reg         dma_ack;
    reg         dma_act_ch;
    reg         dma_act_src_mem;
    reg         dma_act_dst_mem;
    reg         dma_act_word;
    reg [19:0]  dma_act_src;
    reg [19:0]  dma_act_dst;

    localparam [2:0]
        DMA_IDLE   = 3'd0,
        DMA_RD_REQ = 3'd1,
        DMA_RD_CAP = 3'd2,
        DMA_WR_REQ = 3'd3,
        DMA_WR_FIN = 3'd4;

    reg [2:0]  dma_st;
    reg [15:0] dma_buf;
    reg [31:0] saved_biu_din;
    reg        use_saved_din;
    wire       mmu_stall;

    wire dma_busy      = (dma_st != DMA_IDLE);
    wire dma_can_start = !dma_busy && !dma_ack && cpu_rst_n && !cpu_in_reset && dma_req && !mmu_stall;

    wire pace_stall = pace_8mhz_en && !pace_ce;
    assign biu_ce = cpu_rst_n && !mmu_stall && !periph_io_wait && !dma_busy && !dma_can_start && !pace_stall && !fpu_host_req;

    // Latch 8087 ESC coprocessor requests for Hazard3 execution engine
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fpu_host_req     <= 1'b0;
            fpu_host_op      <= 8'd0;
            fpu_host_modrm   <= 8'd0;
            fpu_host_ea      <= 20'd0;
            fpu_host_has_mem <= 1'b0;
            fpu_host_mcu80   <= 8'h07;
            fpu_host_cs      <= 16'd0;
            fpu_host_ip      <= 16'd0;
        end else if (!cpu_rst_n) begin
            fpu_host_req     <= 1'b0;
        end else begin
            if (fpu_host_done) begin
                fpu_host_req <= 1'b0;
            end else if (cpu_ce && !cpu_in_reset && cpu_fpu_req) begin
                fpu_host_req     <= 1'b1;
                fpu_host_op      <= cpu_fpu_op;
                fpu_host_modrm   <= cpu_fpu_modrm;
                fpu_host_ea      <= cpu_fpu_ea;
                fpu_host_has_mem <= cpu_fpu_has_mem;
                fpu_host_mcu80   <= mcu80_rdata;
                fpu_host_cs      <= cpu_fpu_cs;
                fpu_host_ip      <= cpu_fpu_ip;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Memory Bus Mux (CPU BIU vs. Hardware DMA0/DMA1)
    // -------------------------------------------------------------------------
    wire        dma_mem_rd_req = (dma_st == DMA_RD_REQ) && dma_act_src_mem;
    wire        dma_mem_wr_req = (dma_st == DMA_WR_REQ) && dma_act_dst_mem;

    wire [3:0]  dma_wmask_calc = dma_act_word
                                 ? (dma_act_dst[1] ? 4'b1100 : 4'b0011)
                                 : (4'b0001 << dma_act_dst[1:0]);
    wire [31:0] dma_wdata_calc = dma_act_word
                                 ? {dma_buf, dma_buf}
                                 : {dma_buf[7:0], dma_buf[7:0], dma_buf[7:0], dma_buf[7:0]};

    wire        mmu_req_en   = dma_busy ? (dma_mem_rd_req || dma_mem_wr_req) : (biu_ce && biu_ram_mreq);
    wire        mmu_req_wr   = dma_busy ? dma_mem_wr_req : biu_ram_wr;
    wire [17:0] mmu_req_addr = dma_busy ? (dma_mem_rd_req ? dma_act_src[19:2] : dma_act_dst[19:2])
                                        : biu_ram_addr[17:0];
    wire [31:0] mmu_req_wdata= dma_busy ? dma_wdata_calc : biu_ram_dout;
    wire [3:0]  mmu_req_wmask= dma_busy ? dma_wmask_calc : biu_ram_wmask;
    wire [31:0] mmu_req_rdata;

    assign biu_ram_din = use_saved_din ? saved_biu_din : mmu_req_rdata;

    wire [15:0] dma_mem_rdata16 =
        (dma_act_src[1:0] == 2'b00) ? mmu_req_rdata[15:0] :
        (dma_act_src[1:0] == 2'b01) ? {8'h00, mmu_req_rdata[15:8]} :
        (dma_act_src[1:0] == 2'b10) ? mmu_req_rdata[31:16] :
                                      {8'h00, mmu_req_rdata[31:24]};

    // -------------------------------------------------------------------------
    // Unified I/O Bus (CPU IORQ vs. Hardware DMA0/DMA1 I/O transfers)
    // -------------------------------------------------------------------------
    wire        cpu_io_strobe = cpu_ce && !cpu_in_reset && cpu_iorq;
    wire        dma_io_rd     = (dma_st == DMA_RD_REQ) && !dma_act_src_mem;
    wire        dma_io_wr     = (dma_st == DMA_WR_REQ) && !dma_act_dst_mem;

    wire        io_rd_any     = dma_busy ? dma_io_rd    : (cpu_io_strobe && !cpu_wr);
    wire        io_wr_any     = dma_busy ? dma_io_wr    : (cpu_io_strobe &&  cpu_wr);
    wire        io_word_any   = dma_busy ? dma_act_word : cpu_word;
    wire [15:0] io_addr_any   = dma_busy ? (dma_io_rd ? dma_act_src[15:0] : dma_act_dst[15:0])
                                         : cpu_addr[15:0];
    wire [15:0] io_wdata_any  = dma_busy ? dma_buf      : cpu_dout;

    // Internal Nimbus I/O Port Decode
    wire dec_pcb   = (io_addr_any[15:8] == 8'hFF);
    wire dec_mcu80 = (io_addr_any[15:1] == 15'h0040); // $0080-$0081
    wire dec_reg92 = (io_addr_any == 16'h0092);
    wire dec_ipc   = (io_addr_any[15:2] == 14'h0030); // $00C0-$00C3
    wire dec_sio   = (io_addr_any[15:3] == 13'h001E); // $00F0-$00F7
    wire dec_int   = dec_pcb || dec_mcu80 || dec_reg92 || dec_ipc || dec_sio;

    wire        cpu_io_rd_ungated = cpu_rst_n && !cpu_in_reset && !mmu_stall && !dma_busy && !dma_can_start && biu_ce186 && cpu_iorq && !cpu_wr;
    assign periph_io_rd_raw = (dma_busy ? dma_io_rd : cpu_io_rd_ungated) && !dec_int;
    assign periph_io_rd     = io_rd_any && !dec_int;
    assign periph_io_wr    = io_wr_any && !dec_int;
    assign periph_io_word  = io_word_any;
    assign periph_io_addr  = io_addr_any;
    assign periph_io_wdata = io_wdata_any;

    // -------------------------------------------------------------------------
    // Core Nimbus Modules
    // -------------------------------------------------------------------------
    wire [9:0]  rom_base_a19_10;
    wire [15:0] pcb_io_rdata;
    wire [7:0]  mcu80_rdata;
    wire [7:0]  reg92_rdata;
    wire [7:0]  ipc_rdata;
    wire [7:0]  sio_rdata;
    wire        int0_req, int0_ack;
    wire [7:0]  int0_vec;
    wire        ipc_irq_8c, ipc_irq_8f;
    wire        sio_irq_req, sio_irq_ack;
    wire [7:0]  sio_irq_vec;

    assign dbg_mcu80     = mcu80_rdata;
    assign dbg_reg92     = reg92_rdata;
    assign dbg_umcs_base = rom_base_a19_10;

    nimbus_pcb186 u_pcb (
        .clk             (clk),
        .rst_n           (cpu_rst_n),
        .tmr_tick_2mhz   (tmr_tick_2mhz),
        .io_rd           (io_rd_any && dec_pcb),
        .io_wr           (io_wr_any && dec_pcb),
        .io_addr         (io_addr_any[7:0]),
        .io_wr_data      (io_wdata_any),
        .io_rd_data      (pcb_io_rdata),
        .int0_req        (int0_req),
        .int0_vec        (int0_vec),
        .int0_ack        (int0_ack),
        .int3_req        (ext_via_int3),
        .drq0            (ext_drq0),
        .drq1            (ext_drq1),
        .cpu_intr        (pcb_intr),
        .cpu_inta        (cpu_ce && !cpu_in_reset && cpu_inta),
        .intr_vec        (pcb_intr_vec),
        .rom_base_a19_10 (rom_base_a19_10),
        .esc_trap        (pcb_esc_trap),
        .dma_req         (dma_req),
        .dma_ch          (dma_ch),
        .dma_src_is_mem  (dma_src_is_mem),
        .dma_dst_is_mem  (dma_dst_is_mem),
        .dma_word        (dma_word),
        .dma_src_addr    (dma_src_addr),
        .dma_dst_addr    (dma_dst_addr),
        .dma_ack         (dma_ack),
        .dma_ack_ch      (dma_act_ch)
    );

    nimbus_mmu_mem #(
        .BIOS_IN_EXT  (BIOS_IN_EXT),
        .L1_ADDR_BITS (L1_ADDR_BITS)
    ) u_mmu (
        .clk             (clk),
        .rst_n           (rst_n),
        .mcu80_wr        (io_wr_any && dec_mcu80),
        .mcu80_wdata     (io_wdata_any[7:0]),
        .mcu80_rdata     (mcu80_rdata),
        .ram_1536k_en    (ram_1536k_en),
        .rom_base_a19_10 (rom_base_a19_10),
        .req_en          (mmu_req_en),
        .req_wr          (mmu_req_wr),
        .req_dword_addr  (mmu_req_addr),
        .req_wdata       (mmu_req_wdata),
        .req_wmask       (mmu_req_wmask),
        .req_rdata       (mmu_req_rdata),
        .req_stall       (mmu_stall),
        .host_rom_en     (host_rom_en),
        .host_rom_wr     (host_rom_wr),
        .host_rom_addr   (host_rom_addr),
        .host_rom_wdata  (host_rom_wdata),
        .host_rom_rdata  (host_rom_rdata),
        .host_inv_en     (host_inv_en),
        .host_inv_idx    (host_inv_idx),
        .ext_req         (ext_req),
        .ext_we          (ext_we),
        .ext_dword_addr  (ext_dword_addr),
        .ext_wdata       (ext_wdata),
        .ext_wstrb       (ext_wstrb),
        .ext_rdata       (ext_rdata),
        .ext_done        (ext_done)
    );

    nimbus_irq_ctrl u_irq (
        .clk              (clk),
        .rst_n            (cpu_rst_n),
        .soft_rst         (mcu80_rdata[7]),
        .reg92_wr         (io_wr_any && dec_reg92),
        .reg92_wdata      (io_wdata_any[7:0]),
        .reg92_rdata      (reg92_rdata),
        .disk_irq_level   (ext_disk_irq),
        .mouse_irq_pulse  (ext_mouse_irq_pulse),
        .mouse_irq_vec    (ext_mouse_irq_vec),
        .ipc_irq_8c_pulse (ipc_irq_8c),
        .ipc_irq_8f_pulse (ipc_irq_8f),
        .sio_irq_req      (sio_irq_req),
        .sio_irq_vec      (sio_irq_vec),
        .sio_irq_ack      (sio_irq_ack),
        .int0_req         (int0_req),
        .int0_vec         (int0_vec),
        .int0_ack         (int0_ack)
    );

    // Keep ER59256 NVRAM across cpu_hold_rst and soft reset.
    nimbus_ipc u_ipc (
        .clk            (clk),
        .rst_n          (rst_n),
        .soft_rst       (cpu_hold_rst || mcu80_rdata[7]),
        .io_rd          (io_rd_any && dec_ipc),
        .io_wr          (io_wr_any && dec_ipc),
        .io_is_cmd      (io_addr_any[1]),
        .io_wdata       (io_wdata_any[7:0]),
        .io_rdata       (ipc_rdata),
        .irq_8c_pulse   (ipc_irq_8c),
        .irq_8f_pulse   (ipc_irq_8f),
        .host_nv_wr     (host_nv_wr),
        .host_nv_addr   (host_nv_addr),
        .host_nv_wdata  (host_nv_wdata),
        .host_nv_rdata  (host_nv_rdata),
        .host_dirty_clr (host_dirty_clr),
        .nvram_dirty    (nvram_dirty)
    );

    nimbus_sio u_sio (
        .clk             (clk),
        .rst_n           (cpu_rst_n),
        .soft_rst        (mcu80_rdata[7]),
        .io_rd           (io_rd_any && dec_sio),
        .io_wr           (io_wr_any && dec_sio),
        .io_addr         (io_addr_any[2:0]),
        .io_wdata        (io_wdata_any[7:0]),
        .io_rdata        (sio_rdata),
        .irq_req         (sio_irq_req),
        .irq_vec         (sio_irq_vec),
        .irq_ack         (sio_irq_ack),
        .cha_rx_push     (cha_rx_push),
        .cha_rx_fire_irq (cha_rx_fire_irq),
        .cha_rx_data     (cha_rx_data),
        .cha_rx_full     (cha_rx_full),
        .chb_rx_push     (chb_rx_push),
        .chb_rx_data     (chb_rx_data),
        .chb_rx_full     (chb_rx_full),
        .chb_tx_pop      (chb_tx_pop),
        .chb_tx_data     (chb_tx_data),
        .chb_tx_empty    (chb_tx_empty)
    );

    // -------------------------------------------------------------------------
    // I/O Read Data Mux
    // -------------------------------------------------------------------------
    reg [15:0] io_rdata_mux;
    always @(*) begin
        if (dec_pcb)        io_rdata_mux = pcb_io_rdata;
        else if (dec_mcu80) io_rdata_mux = {8'h00, mcu80_rdata};
        else if (dec_reg92) io_rdata_mux = {8'h00, reg92_rdata};
        else if (dec_ipc)   io_rdata_mux = {8'h00, ipc_rdata};
        else if (dec_sio)   io_rdata_mux = {8'h00, sio_rdata};
        else                io_rdata_mux = periph_io_rdata;
    end

    assign cpu_din = cpu_inta ? {8'h00, pcb_intr_vec} : (cpu_iorq ? io_rdata_mux : biu_cpu_dout);

    // -------------------------------------------------------------------------
    // DMA FSM Progression
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_st          <= DMA_IDLE;
            dma_buf         <= 16'd0;
            dma_ack         <= 1'b0;
            dma_act_ch      <= 1'b0;
            dma_act_src_mem <= 1'b0;
            dma_act_dst_mem <= 1'b0;
            dma_act_word    <= 1'b0;
            dma_act_src     <= 20'd0;
            dma_act_dst     <= 20'd0;
            saved_biu_din   <= 32'd0;
            use_saved_din   <= 1'b0;
        end else if (!cpu_rst_n) begin
            dma_st          <= DMA_IDLE;
            dma_buf         <= 16'd0;
            dma_ack         <= 1'b0;
            dma_act_ch      <= 1'b0;
            dma_act_src_mem <= 1'b0;
            dma_act_dst_mem <= 1'b0;
            dma_act_word    <= 1'b0;
            dma_act_src     <= 20'd0;
            dma_act_dst     <= 20'd0;
            saved_biu_din   <= 32'd0;
            use_saved_din   <= 1'b0;
        end else begin
            dma_ack <= 1'b0;
            if (biu_ce)
                use_saved_din <= 1'b0;
            case (dma_st)
                DMA_IDLE: begin
                    if (dma_can_start) begin
                        if (!use_saved_din) begin
                            saved_biu_din <= mmu_req_rdata;
                            use_saved_din <= 1'b1;
                        end
                        dma_act_ch      <= dma_ch;
                        dma_act_src_mem <= dma_src_is_mem;
                        dma_act_dst_mem <= dma_dst_is_mem;
                        dma_act_word    <= dma_word;
                        dma_act_src     <= dma_src_addr;
                        dma_act_dst     <= dma_dst_addr;
                        dma_st          <= DMA_RD_REQ;
                    end
                end
                DMA_RD_REQ: begin
                    if (dma_act_src_mem) begin
                        dma_st <= DMA_RD_CAP;
                    end else if (!periph_io_wait) begin
                        dma_buf <= dma_act_word ? io_rdata_mux : {8'h00, io_rdata_mux[7:0]};
                        dma_st  <= DMA_WR_REQ;
                    end
                end
                DMA_RD_CAP: begin
                    if (!mmu_stall) begin
                        dma_buf <= dma_act_word ? dma_mem_rdata16 : {8'h00, dma_mem_rdata16[7:0]};
                        dma_st  <= DMA_WR_REQ;
                    end
                end
                DMA_WR_REQ: begin
                    if (dma_act_dst_mem) begin
                        dma_st <= DMA_WR_FIN;
                    end else if (!periph_io_wait) begin
                        dma_ack <= 1'b1;
                        dma_st  <= DMA_IDLE;
                    end
                end
                DMA_WR_FIN: begin
                    if (!mmu_stall) begin
                        dma_ack <= 1'b1;
                        dma_st  <= DMA_IDLE;
                    end
                end
                default: dma_st <= DMA_IDLE;
            endcase
        end
    end
endmodule
