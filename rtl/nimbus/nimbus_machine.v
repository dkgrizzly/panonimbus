// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — Complete Mostly-RTL Research Machines Nimbus PC-186 Machine
// Integrates nimbus_core (Next186 + PCB186 HW DMA0/1 + MMU/L1 + IPC + SIO + IRQ),
// nimbus_vga (1280x1024@60 DVI-I/VGA + OSD), nimbus_ay8910 (WM8750 I2S + Kbd IPC),
// nimbus_mouse_js, nimbus_via6522, nimbus_fdc_if (WD2793), and nimbus_sasi_if.

`timescale 1ns / 1ps

module nimbus_machine #(
    parameter integer BIOS_IN_EXT  = 0,
    parameter integer L1_ADDR_BITS = 12,
    parameter integer OSD_COMPACT  = 0,
    parameter integer MCLK_USB_12M = 0,
    parameter integer CLK_DIV3     = 0
) (
    input  wire        clk_cpu,          // 25.000 MHz synchronous Nimbus clock
    input  wire        rst_n,
    input  wire        cpu_hold_rst,
    input  wire        pace_8mhz_en,
    input  wire        ram_1536k_en,
    input  wire        fpu_en,
    input  wire        util_en,

    // Hazard3 8087 FPU Coprocessor Handshake, L1 Invalidate & Utility Board RTC
    output wire        fpu_host_req,
    output wire [7:0]  fpu_host_op,
    output wire [7:0]  fpu_host_modrm,
    output wire [19:0] fpu_host_ea,
    output wire        fpu_host_has_mem,
    output wire [7:0]  fpu_host_mcu80,
    output wire [15:0] fpu_host_cs,
    output wire [15:0] fpu_host_ip,
    input  wire        fpu_host_done,
    input  wire        host_inv_en,
    input  wire [11:0] host_inv_idx,
    input  wire        host_rtc_wr,
    input  wire        host_rtc_sel,
    input  wire [31:0] host_rtc_wdata,
    output wire [31:0] host_rtc_time_r,
    output wire [31:0] host_rtc_date_r,

    // BIOS ROM BRAM Loader (Hazard3)
    input  wire        host_rom_en,
    input  wire        host_rom_wr,
    input  wire [13:0] host_rom_addr,
    input  wire [31:0] host_rom_wdata,
    output wire [31:0] host_rom_rdata,

    // NVRAM Persistence Port (Hazard3)
    input  wire        host_nv_wr,
    input  wire [3:0]  host_nv_addr,
    input  wire [15:0] host_nv_wdata,
    output wire [15:0] host_nv_rdata,
    input  wire        host_dirty_clr,
    output wire        nvram_dirty,

    // OSD Control Port (Hazard3)
    input  wire        osd_clk,
    input  wire        osd_en,
    input  wire        osd_wr,
    input  wire [11:0] osd_addr,
    input  wire [15:0] osd_wdata,

    // Keyboard (SIO Ch A), Serial/Network (SIO Ch B), Mouse & Joystick Injection (Hazard3)
    input  wire        host_kbd_push,
    input  wire [7:0]  host_kbd_scancode,
    output wire        host_kbd_full,
    input  wire        chb_rx_push,
    input  wire [7:0]  chb_rx_data,
    output wire        chb_rx_full,
    input  wire        chb_tx_pop,
    output wire [7:0]  chb_tx_data,
    output wire        chb_tx_empty,
    input  wire        host_mouse_wr,
    input  wire signed [7:0] host_mouse_dx,
    input  wire signed [7:0] host_mouse_dy,
    input  wire [2:0]  host_mouse_btn,
    input  wire        host_js_wr,
    input  wire        host_js_port,
    input  wire [3:0]  host_js_dirs,

    // Floppy Block Server Interface (Hazard3)
    input  wire [1:0]  fdc_drv_present,
    input  wire [1:0]  fdc_drv_wp,
    output wire        fdc_host_req,
    output wire        fdc_host_req_wr,
    output wire        fdc_host_req_drv,
    output wire        fdc_host_req_side,
    output wire [7:0]  fdc_host_req_track,
    output wire [7:0]  fdc_host_req_sector,
    input  wire        fdc_host_done,
    input  wire        fdc_host_err,
    input  wire        fdc_buf_wr,
    input  wire [8:0]  fdc_buf_addr,
    input  wire [7:0]  fdc_buf_wdata,
    output wire [7:0]  fdc_buf_rdata,

    // SASI/SCSI Block Server Interface (Hazard3)
    output wire        sasi_host_cdb_req,
    output wire        sasi_host_data_req,
    output wire [79:0] sasi_host_cdb_flat,
    input  wire        sasi_host_resp_wr,
    input  wire [2:0]  sasi_host_resp_phase,
    input  wire [9:0]  sasi_host_resp_len,
    input  wire [7:0]  sasi_host_resp_status,
    input  wire        sasi_host_resp_more,
    input  wire        sasi_buf_wr,
    input  wire [8:0]  sasi_buf_addr,
    input  wire [7:0]  sasi_buf_wdata,
    output wire [7:0]  sasi_buf_rdata,

    // External RAM / DDR2 Master Port (clk_cpu domain)
    output wire        ext_req,
    output wire        ext_we,
    output wire [18:0] ext_dword_addr,
    output wire [31:0] ext_wdata,
    output wire [3:0]  ext_wstrb,
    input  wire [31:0] ext_rdata,
    input  wire        ext_done,

    // 1280x1024@60 Video Output (pix_clk = 108.000 MHz)
    input  wire        pix_clk,
    input  wire        pix_rst_n,
    output wire        vid_hsync,
    output wire        vid_vsync,
    output wire        vid_de,
    output wire [7:0]  vid_r,
    output wire [7:0]  vid_g,
    output wire [7:0]  vid_b,
    output wire        vid_frame_tick,

    // Philips I2S Audio Output (WM8750BL)
    input  wire        audio_mclk,
    input  wire        audio_rst_n,
    output wire        audio_bclk,
    output wire        audio_daclrc,
    output wire        audio_dacdat,
    output wire        audio_adclrc,
    output wire signed [15:0] dbg_pcm_l,
    output wire signed [15:0] dbg_pcm_r,

    // Telemetry
    output wire [15:0] dbg_cs,
    output wire [15:0] dbg_ip,
    output wire        dbg_halt,
    output wire [7:0]  dbg_mcu80,
    output wire [7:0]  dbg_reg92
);

    // 2.000 MHz Bresenham tick for AY-3-8910 PSG
    localparam [4:0] PSG_STEP = (CLK_DIV3 != 0) ? 5'd3 : 5'd2;
    reg [4:0] psg_acc;
    reg       tick_2mhz;
    wire [5:0] psg_next = {1'b0, psg_acc} + {1'b0, PSG_STEP};
    always @(posedge clk_cpu or negedge rst_n) begin
        if (!rst_n) begin
            psg_acc   <= 5'd0;
            tick_2mhz <= 1'b0;
        end else if (psg_next >= 6'd25) begin
            psg_acc   <= psg_next - 6'd25;
            tick_2mhz <= 1'b1;
        end else begin
            psg_acc   <= psg_next[4:0];
            tick_2mhz <= 1'b0;
        end
    end

    wire        periph_io_rd_raw, periph_io_rd, periph_io_wr, periph_io_word;
    wire [15:0] periph_io_addr, periph_io_wdata;
    wire [9:0]  unused_umcs;

    // Peripheral Address Decode
    wire        util_trap_en;
    wire        util_sync_nmi;
    wire sel_vga   = (periph_io_addr <= 16'h002F) && !(util_trap_en && periph_io_addr == 16'h0021);
    wire sel_util  = util_en && (periph_io_addr >= 16'h0030 && periph_io_addr <= 16'h003F);
    wire sel_mjs   = (periph_io_addr >= 16'h00A0 && periph_io_addr <= 16'h00A5);
    wire sel_psg   = (periph_io_addr >= 16'h00E0 && periph_io_addr <= 16'h00EF);
    wire sel_r400  = (periph_io_addr == 16'h0400);
    wire sel_fdc   = (periph_io_addr >= 16'h0408 && periph_io_addr <= 16'h040F);
    wire sel_sasi  = (periph_io_addr >= 16'h0410 && periph_io_addr <= 16'h041F);
    wire sel_via   = (periph_io_addr >= 16'h0480 && periph_io_addr <= 16'h049F);

    wire [15:0] vga_rdata, util_rdata;
    wire        vga_wait;
    wire [7:0]  mjs_rdata, psg_rdata, fdc_rdata, sasi_rdata, via_rdata;
    wire [7:0]  reg400;
    wire        fdc_irq, fdc_drq, fdc_motor_on, fdc_cur_present;
    wire        sasi_irq, sasi_drq;
    wire        via_irq;
    wire        mouse_irq_pulse;
    wire [7:0]  mouse_irq_vec;
    wire        kbd_reply_push, kbd_reply_fire_irq;
    wire [7:0]  kbd_reply_data;

    // Multiplex SIO Ch A RX between AY-3-8910 keyboard IPC replies and Hazard3 HID/KVM scancodes
    wire       cha_push     = kbd_reply_push || host_kbd_push;
    wire       cha_fire_irq = kbd_reply_push ? kbd_reply_fire_irq : 1'b1;
    wire [7:0] cha_data     = kbd_reply_push ? kbd_reply_data : host_kbd_scancode;

    reg [15:0] periph_rdata_mux;
    always @(*) begin
        if (sel_vga)                 periph_rdata_mux = vga_rdata;
        else if (sel_util)           periph_rdata_mux = util_rdata;
        else if (sel_mjs)            periph_rdata_mux = {8'h00, mjs_rdata};
        else if (sel_psg)            periph_rdata_mux = {8'h00, psg_rdata};
        else if (sel_r400 || sel_fdc)periph_rdata_mux = {8'h00, fdc_rdata};
        else if (sel_sasi)           periph_rdata_mux = {8'h00, sasi_rdata};
        else if (sel_via)            periph_rdata_mux = {8'h00, via_rdata};
        else                         periph_rdata_mux = 16'hFFFF;
    end

    nimbus_core #(
        .BIOS_IN_EXT  (BIOS_IN_EXT),
        .L1_ADDR_BITS (L1_ADDR_BITS),
        .CLK_DIV3     (CLK_DIV3)
    ) u_core (
        .clk                 (clk_cpu),
        .rst_n               (rst_n),
        .cpu_hold_rst        (cpu_hold_rst),
        .pace_8mhz_en        (pace_8mhz_en),
        .ram_1536k_en        (ram_1536k_en),
        .fpu_en              (fpu_en),
        .host_rom_en         (host_rom_en),
        .host_rom_wr         (host_rom_wr),
        .host_rom_addr       (host_rom_addr),
        .host_rom_wdata      (host_rom_wdata),
        .host_rom_rdata      (host_rom_rdata),
        .host_nv_wr          (host_nv_wr),
        .host_nv_addr        (host_nv_addr),
        .host_nv_wdata       (host_nv_wdata),
        .host_nv_rdata       (host_nv_rdata),
        .host_dirty_clr      (host_dirty_clr),
        .nvram_dirty         (nvram_dirty),
        .cha_rx_push         (cha_push),
        .cha_rx_fire_irq     (cha_fire_irq),
        .cha_rx_data         (cha_data),
        .cha_rx_full         (host_kbd_full),
        .chb_rx_push         (chb_rx_push),
        .chb_rx_data         (chb_rx_data),
        .chb_rx_full         (chb_rx_full),
        .chb_tx_pop          (chb_tx_pop),
        .chb_tx_data         (chb_tx_data),
        .chb_tx_empty        (chb_tx_empty),
        .ext_req             (ext_req),
        .ext_we              (ext_we),
        .ext_dword_addr      (ext_dword_addr),
        .ext_wdata           (ext_wdata),
        .ext_wstrb           (ext_wstrb),
        .ext_rdata           (ext_rdata),
        .ext_done            (ext_done),
        .periph_io_rd_raw    (periph_io_rd_raw),
        .periph_io_rd        (periph_io_rd),
        .periph_io_wr        (periph_io_wr),
        .periph_io_word      (periph_io_word),
        .periph_io_addr      (periph_io_addr),
        .periph_io_wdata     (periph_io_wdata),
        .periph_io_rdata     (periph_rdata_mux),
        .periph_io_wait      (sel_vga && vga_wait),
        .ext_disk_irq        (fdc_irq || sasi_irq),
        .ext_mouse_irq_pulse (mouse_irq_pulse),
        .ext_mouse_irq_vec   (mouse_irq_vec),
        .ext_via_int3        (via_irq),
        .ext_drq0            (1'b0),
        .ext_drq1            (fdc_drq || sasi_drq),
        .ext_sync_nmi        (util_sync_nmi),
        .fpu_host_req        (fpu_host_req),
        .fpu_host_op         (fpu_host_op),
        .fpu_host_modrm      (fpu_host_modrm),
        .fpu_host_ea         (fpu_host_ea),
        .fpu_host_has_mem    (fpu_host_has_mem),
        .fpu_host_mcu80      (fpu_host_mcu80),
        .fpu_host_cs         (fpu_host_cs),
        .fpu_host_ip         (fpu_host_ip),
        .fpu_host_done       (fpu_host_done),
        .host_inv_en         (host_inv_en),
        .host_inv_idx        (host_inv_idx),
        .dbg_cs              (dbg_cs),
        .dbg_ip              (dbg_ip),
        .dbg_halt            (dbg_halt),
        .dbg_mcu80           (dbg_mcu80),
        .dbg_reg92           (dbg_reg92),
        .dbg_umcs_base       (unused_umcs)
    );

    nimbus_vga #(
        .OSD_COMPACT (OSD_COMPACT)
    ) u_vga (
        .clk_cpu        (clk_cpu),
        .rst_n          (rst_n),
        .io_rd_raw      (periph_io_rd_raw && sel_vga),
        .io_rd          (periph_io_rd && sel_vga),
        .io_wr          (periph_io_wr && sel_vga),
        .io_word        (periph_io_word),
        .io_addr        (periph_io_addr[5:0]),
        .io_wdata       (periph_io_wdata),
        .io_rdata       (vga_rdata),
        .io_wait        (vga_wait),
        .osd_clk        (osd_clk),
        .osd_en         (osd_en),
        .osd_wr         (osd_wr),
        .osd_addr       (osd_addr),
        .osd_wdata      (osd_wdata),
        .pix_clk        (pix_clk),
        .pix_rst_n      (pix_rst_n),
        .vid_hsync      (vid_hsync),
        .vid_vsync      (vid_vsync),
        .vid_de         (vid_de),
        .vid_r          (vid_r),
        .vid_g          (vid_g),
        .vid_b          (vid_b),
        .vid_frame_tick (vid_frame_tick)
    );

    nimbus_ibm_util u_ibm_util (
        .clk             (clk_cpu),
        .rst_n           (rst_n && !cpu_hold_rst),
        .util_en         (util_en),
        .io_rd           (periph_io_rd && sel_util),
        .io_wr           (periph_io_wr && sel_util),
        .io_word         (periph_io_word),
        .io_addr         (periph_io_addr[3:0]),
        .io_wdata        (periph_io_wdata),
        .io_rdata        (util_rdata),
        .snoop_io_rd     (periph_io_rd),
        .snoop_io_wr     (periph_io_wr),
        .snoop_word      (periph_io_word),
        .snoop_addr      (periph_io_addr),
        .snoop_wdata     (periph_io_wdata),
        .trap_en_out     (util_trap_en),
        .sync_nmi        (util_sync_nmi),
        .host_rtc_wr     (host_rtc_wr),
        .host_rtc_sel    (host_rtc_sel),
        .host_rtc_wdata  (host_rtc_wdata),
        .host_rtc_time_r (host_rtc_time_r),
        .host_rtc_date_r (host_rtc_date_r)
    );

    nimbus_ay8910 #(
        .MCLK_USB_12M (MCLK_USB_12M)
    ) u_psg (
        .clk_cpu            (clk_cpu),
        .rst_n              (rst_n && !cpu_hold_rst),
        .tick_2mhz          (tick_2mhz),
        .io_rd              (periph_io_rd && sel_psg),
        .io_wr              (periph_io_wr && sel_psg),
        .io_is_data         (periph_io_addr[1]),
        .io_wdata           (periph_io_wdata[7:0]),
        .io_rdata           (psg_rdata),
        .kbd_reply_push     (kbd_reply_push),
        .kbd_reply_fire_irq (kbd_reply_fire_irq),
        .kbd_reply_data     (kbd_reply_data),
        .audio_mclk         (audio_mclk),
        .audio_rst_n        (audio_rst_n),
        .audio_bclk         (audio_bclk),
        .audio_daclrc       (audio_daclrc),
        .audio_dacdat       (audio_dacdat),
        .audio_adclrc       (audio_adclrc),
        .dbg_pcm_l          (dbg_pcm_l),
        .dbg_pcm_r          (dbg_pcm_r)
    );

    nimbus_mouse_js u_mouse_js (
        .clk             (clk_cpu),
        .rst_n           (rst_n && !cpu_hold_rst),
        .mouse_irq_en    (dbg_reg92[3]),
        .io_rd           (periph_io_rd && sel_mjs),
        .io_wr           (periph_io_wr && sel_mjs),
        .io_addr         (periph_io_addr[2:0]),
        .io_wdata        (periph_io_wdata[7:0]),
        .io_rdata        (mjs_rdata),
        .mouse_irq_pulse (mouse_irq_pulse),
        .mouse_irq_vec   (mouse_irq_vec),
        .host_mouse_wr   (host_mouse_wr),
        .host_dx         (host_mouse_dx),
        .host_dy         (host_mouse_dy),
        .host_buttons    (host_mouse_btn),
        .host_js_wr      (host_js_wr),
        .host_js_port    (host_js_port),
        .host_js_dirs    (host_js_dirs)
    );

    wire [7:0] unused_pa, unused_pb;
    nimbus_via6522 u_via (
        .clk      (clk_cpu),
        .rst_n    (rst_n && !cpu_hold_rst),
        .io_rd    (periph_io_rd && sel_via),
        .io_wr    (periph_io_wr && sel_via),
        .io_reg   (periph_io_addr[4:1]),
        .io_wdata (periph_io_wdata[7:0]),
        .io_rdata (via_rdata),
        .pa_in    (8'hFF),
        .pa_out   (unused_pa),
        .pb_in    (8'hFF),
        .pb_out   (unused_pb),
        .via_irq  (via_irq)
    );

    nimbus_fdc_if u_fdc (
        .clk              (clk_cpu),
        .rst_n            (rst_n && !cpu_hold_rst),
        .soft_rst         (dbg_mcu80[7]),
        .io_rd            (periph_io_rd && (sel_r400 || sel_fdc)),
        .io_wr            (periph_io_wr && (sel_r400 || sel_fdc)),
        .io_is_400        (sel_r400),
        .io_reg           (periph_io_addr[2:1]),
        .io_wdata         (periph_io_wdata[7:0]),
        .io_rdata         (fdc_rdata),
        .reg400           (reg400),
        .fdc_irq          (fdc_irq),
        .fdc_drq          (fdc_drq),
        .fdc_motor_on     (fdc_motor_on),
        .fdc_cur_present  (fdc_cur_present),
        .host_drv_present (fdc_drv_present),
        .host_drv_wp      (fdc_drv_wp),
        .host_req         (fdc_host_req),
        .host_req_wr      (fdc_host_req_wr),
        .host_req_drv     (fdc_host_req_drv),
        .host_req_side    (fdc_host_req_side),
        .host_req_track   (fdc_host_req_track),
        .host_req_sector  (fdc_host_req_sector),
        .host_done        (fdc_host_done),
        .host_err         (fdc_host_err),
        .buf_host_wr      (fdc_buf_wr),
        .buf_host_addr    (fdc_buf_addr),
        .buf_host_wdata   (fdc_buf_wdata),
        .buf_host_rdata   (fdc_buf_rdata)
    );

    nimbus_sasi_if u_sasi (
        .clk              (clk_cpu),
        .rst_n            (rst_n && !cpu_hold_rst),
        .soft_rst         (dbg_mcu80[7]),
        .io_rd            (periph_io_rd && sel_sasi),
        .io_wr            (periph_io_wr && sel_sasi),
        .io_is_data       (periph_io_addr[3]),
        .io_wdata         (periph_io_wdata[7:0]),
        .io_rdata         (sasi_rdata),
        .fdc_motor_on     (fdc_motor_on),
        .fdc_cur_present  (fdc_cur_present),
        .sasi_dma_en      (reg400[6]),
        .sasi_irq         (sasi_irq),
        .sasi_drq         (sasi_drq),
        .host_cdb_req     (sasi_host_cdb_req),
        .host_data_req    (sasi_host_data_req),
        .host_cdb_flat    (sasi_host_cdb_flat),
        .host_resp_wr     (sasi_host_resp_wr),
        .host_resp_phase  (sasi_host_resp_phase),
        .host_resp_len    (sasi_host_resp_len),
        .host_resp_status (sasi_host_resp_status),
        .host_resp_more   (sasi_host_resp_more),
        .buf_host_wr      (sasi_buf_wr),
        .buf_host_addr    (sasi_buf_addr),
        .buf_host_wdata   (sasi_buf_wdata),
        .buf_host_rdata   (sasi_buf_rdata)
    );

endmodule
