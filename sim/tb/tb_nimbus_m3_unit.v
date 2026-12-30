// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus Milestone 3 — Unit Testbench for AY-3-8910 I2S, Mouse/JS, 6522 VIA,
// WD2793 FDC, and SASI/SCSI Host Adapter.

`timescale 1ns / 1ps

module tb_nimbus_m3_unit;
    reg clk   = 1'b0;
    reg mclk  = 1'b0;
    reg rst_n = 1'b0;
    reg soft_rst = 1'b0;
    always #20 clk  = ~clk;
    always #40 mclk = ~mclk;

    // 1. AY-3-8910
    reg        psg_rd = 1'b0, psg_wr = 1'b0, psg_data = 1'b0;
    reg  [7:0] psg_wd = 8'd0;
    wire [7:0] psg_rdv;
    wire       kbd_push, kbd_firq, bclk, daclrc, dacdat, adclrc;
    wire [7:0] kbd_dat;
    wire signed [15:0] pcm_l, pcm_r;

    nimbus_ay8910 u_psg (
        .clk_cpu(clk), .rst_n(rst_n), .tick_2mhz(1'b1),
        .io_rd(psg_rd), .io_wr(psg_wr), .io_is_data(psg_data), .io_wdata(psg_wd), .io_rdata(psg_rdv),
        .kbd_reply_push(kbd_push), .kbd_reply_fire_irq(kbd_firq), .kbd_reply_data(kbd_dat),
        .audio_mclk(mclk), .audio_rst_n(rst_n),
        .audio_bclk(bclk), .audio_daclrc(daclrc), .audio_dacdat(dacdat), .audio_adclrc(adclrc),
        .dbg_pcm_l(pcm_l), .dbg_pcm_r(pcm_r)
    );

    // 2. Mouse / Joystick
    reg        mjs_rd = 1'b0, mjs_wr = 1'b0, hm_wr = 1'b0, hjs_wr = 1'b0, hjs_p = 1'b0;
    reg  [2:0] mjs_a = 3'd0, hm_btn = 3'd0;
    reg  [7:0] mjs_wd = 8'd0;
    reg signed [7:0] hm_dx = 8'sd0, hm_dy = 8'sd0;
    reg  [3:0] hjs_d = 4'hF;
    wire [7:0] mjs_rdv;
    wire       m_irq_p;
    wire [7:0] m_irq_v;

    nimbus_mouse_js u_mjs (
        .clk(clk), .rst_n(rst_n), .mouse_irq_en(1'b1),
        .io_rd(mjs_rd), .io_wr(mjs_wr), .io_addr(mjs_a), .io_wdata(mjs_wd), .io_rdata(mjs_rdv),
        .mouse_irq_pulse(m_irq_p), .mouse_irq_vec(m_irq_v),
        .host_mouse_wr(hm_wr), .host_dx(hm_dx), .host_dy(hm_dy), .host_buttons(hm_btn),
        .host_js_wr(hjs_wr), .host_js_port(hjs_p), .host_js_dirs(hjs_d)
    );

    // 3. 6522 VIA
    reg        via_rd = 1'b0, via_wr = 1'b0;
    reg  [3:0] via_reg = 4'd0;
    reg  [7:0] via_wd = 8'd0;
    wire [7:0] via_rdv, via_pa, via_pb;
    wire       via_irq;

    nimbus_via6522 u_via (
        .clk(clk), .rst_n(rst_n),
        .io_rd(via_rd), .io_wr(via_wr), .io_reg(via_reg), .io_wdata(via_wd), .io_rdata(via_rdv),
        .pa_in(8'hFF), .pa_out(via_pa), .pb_in(8'hFF), .pb_out(via_pb), .via_irq(via_irq)
    );

    // 4. WD2793 FDC
    reg        fdc_rd = 1'b0, fdc_wr = 1'b0, fdc_400 = 1'b0, fdc_done = 1'b0, fdc_err = 1'b0, fdc_bwr = 1'b0;
    reg  [1:0] fdc_reg = 2'd0;
    reg  [7:0] fdc_wd = 8'd0, fdc_bwd = 8'd0;
    reg  [8:0] fdc_ba = 9'd0;
    wire [7:0] fdc_rdv, reg400, fdc_trk, fdc_sec, fdc_brd;
    wire       fdc_irq, fdc_drq, fdc_mot, fdc_pres, fdc_hreq, fdc_hwr, fdc_hdrv, fdc_hside;

    nimbus_fdc_if u_fdc (
        .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
        .io_rd(fdc_rd), .io_wr(fdc_wr), .io_is_400(fdc_400), .io_reg(fdc_reg), .io_wdata(fdc_wd), .io_rdata(fdc_rdv),
        .reg400(reg400), .fdc_irq(fdc_irq), .fdc_drq(fdc_drq), .fdc_motor_on(fdc_mot), .fdc_cur_present(fdc_pres),
        .host_drv_present(2'b01), .host_drv_wp(2'b00),
        .host_req(fdc_hreq), .host_req_wr(fdc_hwr), .host_req_drv(fdc_hdrv), .host_req_side(fdc_hside),
        .host_req_track(fdc_trk), .host_req_sector(fdc_sec), .host_done(fdc_done), .host_err(fdc_err),
        .buf_host_wr(fdc_bwr), .buf_host_addr(fdc_ba), .buf_host_wdata(fdc_bwd), .buf_host_rdata(fdc_brd)
    );

    // 5. SASI/SCSI
    reg        sasi_rd = 1'b0, sasi_wr = 1'b0, sasi_dat = 1'b0, sasi_rwr = 1'b0, sasi_rmore = 1'b0, sasi_bwr = 1'b0;
    reg  [7:0] sasi_wd = 8'd0, sasi_rstat = 8'd0, sasi_bwd = 8'd0;
    reg  [2:0] sasi_rph = 3'd0;
    reg  [9:0] sasi_rlen = 10'd0;
    reg  [8:0] sasi_ba = 9'd0;
    wire [7:0] sasi_rdv, sasi_brd;
    wire       sasi_irq, sasi_drq, sasi_creq, sasi_dreq;
    wire [79:0] sasi_cdb;

    nimbus_sasi_if u_sasi (
        .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
        .io_rd(sasi_rd), .io_wr(sasi_wr), .io_is_data(sasi_dat), .io_wdata(sasi_wd), .io_rdata(sasi_rdv),
        .fdc_motor_on(fdc_mot), .fdc_cur_present(fdc_pres), .sasi_dma_en(1'b1),
        .sasi_irq(sasi_irq), .sasi_drq(sasi_drq),
        .host_cdb_req(sasi_creq), .host_data_req(sasi_dreq), .host_cdb_flat(sasi_cdb),
        .host_resp_wr(sasi_rwr), .host_resp_phase(sasi_rph), .host_resp_len(sasi_rlen),
        .host_resp_status(sasi_rstat), .host_resp_more(sasi_rmore),
        .buf_host_wr(sasi_bwr), .buf_host_addr(sasi_ba), .buf_host_wdata(sasi_bwd), .buf_host_rdata(sasi_brd)
    );

    integer i, nz_pcm, nz_dac, mouse_irqs;

    initial begin
        rst_n = 1'b0;
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // --- 1. AY-3-8910 Tone A + I2S output check ---
        psg_wr <= 1'b1;
        psg_data <= 1'b0; psg_wd <= 8'd0; @(posedge clk); psg_data <= 1'b1; psg_wd <= 8'd4;  @(posedge clk); // PerA=4
        psg_data <= 1'b0; psg_wd <= 8'd7; @(posedge clk); psg_data <= 1'b1; psg_wd <= 8'h3E; @(posedge clk); // Enable Tone A
        psg_data <= 1'b0; psg_wd <= 8'd8; @(posedge clk); psg_data <= 1'b1; psg_wd <= 8'h0F; @(posedge clk); // VolA=15
        psg_wr <= 1'b0;
        nz_pcm = 0; nz_dac = 0;
        for (i = 0; i < 600; i = i + 1) begin
            @(posedge clk);
            if (pcm_l !== 16'sd0) nz_pcm = nz_pcm + 1;
            if (dacdat === 1'b1)  nz_dac = nz_dac + 1;
        end
        if (nz_pcm < 100 || nz_dac < 10) begin
            $display("FAIL: AY-3-8910/I2S silent nz_pcm=%0d nz_dac=%0d", nz_pcm, nz_dac);
            $finish(1);
        end

        // --- 2. Mouse quadrature + IRQ ---
        hm_wr <= 1'b1; hm_dx <= 8'sd3; hm_dy <= -8'sd2; hm_btn <= 3'b001; @(posedge clk);
        hm_wr <= 1'b0;
        mouse_irqs = 0;
        for (i = 0; i < 6000; i = i + 1) begin
            @(posedge clk);
            if (m_irq_p) mouse_irqs = mouse_irqs + 1;
        end
        if (mouse_irqs != 5) begin
            $display("FAIL: Mouse quadrature expected 5 IRQs, got %0d", mouse_irqs);
            $finish(1);
        end

        // --- 3. 6522 VIA Timer 1 IRQ ---
        via_wr <= 1'b1;
        via_reg <= 4'hE; via_wd <= 8'hC0; @(posedge clk); // Enable T1 IRQ
        via_reg <= 4'h4; via_wd <= 8'h04; @(posedge clk); // T1CL=4
        via_reg <= 4'h5; via_wd <= 8'h00; @(posedge clk); // Start T1
        via_wr <= 1'b0;
        repeat (200) @(posedge clk);
        if (!via_irq) begin $display("FAIL: VIA T1 IRQ did not fire"); $finish(1); end

        // --- 4. WD2793 FDC Read Sector + DRQ1 + IRQ ---
        fdc_wr <= 1'b1; fdc_400 <= 1'b1; fdc_wd <= 8'hA1; @(posedge clk); // Drv0 + Motor + FDC_DMA
        fdc_400 <= 1'b0; fdc_reg <= 2'd2; fdc_wd <= 8'd1; @(posedge clk); // Sector=1
        fdc_reg <= 2'd0; fdc_wd <= 8'h80; @(posedge clk); // Read Sector
        fdc_wr <= 1'b0; @(posedge clk); #1;
        if (!fdc_hreq || fdc_sec !== 8'd1) begin $display("FAIL: FDC host_req not raised"); $finish(1); end
        for (i = 0; i < 512; i = i + 1) begin
            fdc_bwr <= 1'b1; fdc_ba <= i[8:0]; fdc_bwd <= i[7:0] ^ 8'hA5; @(posedge clk);
        end
        fdc_bwr <= 1'b0; fdc_done <= 1'b1; @(posedge clk); fdc_done <= 1'b0; @(posedge clk); #1;
        if (!fdc_drq) begin $display("FAIL: FDC DRQ1 not asserted after host_done"); $finish(1); end
        fdc_reg <= 2'd3;
        for (i = 0; i < 512; i = i + 1) begin
            #1;
            if (fdc_rdv !== (i[7:0] ^ 8'hA5)) begin $display("FAIL: FDC byte %0d mismatch", i); $finish(1); end
            fdc_rd <= 1'b1; @(posedge clk); fdc_rd <= 1'b0;
        end
        @(posedge clk); #1;
        if (!fdc_irq) begin $display("FAIL: FDC completion IRQ not asserted"); $finish(1); end

        // --- 5. SASI/SCSI BUS_FREE loopback, Target ID filter, INQUIRY, and PH_MESSAGE IRQ ---
        sasi_dat <= 1'b0; #1;
        if (sasi_rdv[7:3] !== 5'b00001) begin $display("FAIL: SASI BUS_FREE !MSG expected 1, got %b", sasi_rdv[7:3]); $finish(1); end
        // Verify $0418 data loopback in BUS_FREE and ignore target ID 1 (0x02).
        sasi_wr <= 1'b1; sasi_dat <= 1'b1; sasi_wd <= 8'h02; @(posedge clk);
        sasi_wr <= 1'b0; #1;
        if (sasi_rdv !== 8'h02) begin $display("FAIL: SASI $0418 loopback expected 0x02, got 0x%02x", sasi_rdv); $finish(1); end
        sasi_wr <= 1'b1; sasi_dat <= 1'b0; sasi_wd <= 8'h06; @(posedge clk);
        sasi_wr <= 1'b0; @(posedge clk); #1;
        if (sasi_rdv[7:3] !== 5'b00001) begin $display("FAIL: SASI target ID 1 must stay in BUS_FREE"); $finish(1); end
        // Select target ID 0 (0x01).
        sasi_wr <= 1'b1; sasi_dat <= 1'b1; sasi_wd <= 8'h01; @(posedge clk);
        sasi_dat <= 1'b0; sasi_wd <= 8'h06; @(posedge clk); // SEL | IRQ_EN
        sasi_dat <= 1'b1;
        sasi_wd <= 8'h12; @(posedge clk); // INQUIRY
        sasi_wd <= 8'h00; @(posedge clk);
        sasi_wd <= 8'h00; @(posedge clk);
        sasi_wd <= 8'h00; @(posedge clk);
        sasi_wd <= 8'h04; @(posedge clk);
        sasi_wd <= 8'h00; @(posedge clk);
        sasi_wr <= 1'b0; @(posedge clk); #1;
        if (!sasi_creq || sasi_cdb[7:0] !== 8'h12) begin $display("FAIL: SASI CDB capture failed"); $finish(1); end
        sasi_bwr <= 1'b1; sasi_ba <= 9'd0; sasi_bwd <= 8'h52; @(posedge clk); // 'R'
        sasi_bwr <= 1'b0;
        sasi_rwr <= 1'b1; sasi_rph <= 3'd2; sasi_rlen <= 10'd1; sasi_rstat <= 8'h00; sasi_rmore <= 1'b0;
        @(posedge clk); sasi_rwr <= 1'b0; @(posedge clk); #1;
        if (!sasi_drq) begin $display("FAIL: SASI DRQ1 not asserted"); $finish(1); end
        sasi_dat <= 1'b1; #1;
        if (sasi_rdv !== 8'h52) begin $display("FAIL: SASI data mismatch"); $finish(1); end
        sasi_rd <= 1'b1; @(posedge clk); sasi_rd <= 1'b0; @(posedge clk); #1;
        if (!sasi_irq) begin $display("FAIL: SASI status IRQ not asserted"); $finish(1); end
        // Read STATUS byte to advance to PH_MESSAGE. IRQ must stay active.
        sasi_rd <= 1'b1; @(posedge clk); sasi_rd <= 1'b0; @(posedge clk); #1;
        if (!sasi_irq) begin $display("FAIL: SASI PH_MESSAGE IRQ not asserted"); $finish(1); end
        // Read MESSAGE byte to return to BUS_FREE.
        sasi_rd <= 1'b1; @(posedge clk); sasi_rd <= 1'b0; @(posedge clk); #1;
        if (sasi_irq) begin $display("FAIL: SASI IRQ did not clear in BUS_FREE"); $finish(1); end

        $display("PASS: PanoNimbus M3 unit test (AY-3-8910 I2S + Mouse/JS + 6522 VIA + WD2793 FDC + SASI)");
        $finish(0);
    end
endmodule
