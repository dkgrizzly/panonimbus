// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus Milestone 1 — Unit Testbench for PCB186 (HW DMA0/1), MMU/L1 Cache,
// 8031 IPC/NVRAM, Z80-SIO/2, and $0092 Cascade IRQ Controller.

`timescale 1ns / 1ps

module tb_nimbus_m1_unit;
    reg        clk = 1'b0;
    reg        rst_n = 1'b0;
    reg        soft_rst = 1'b0;
    always #20 clk = ~clk; // 25 MHz

    // ---- 1. Test nimbus_ipc + nimbus_irq_ctrl + nimbus_sio ----
    reg        ipc_rd = 1'b0, ipc_wr = 1'b0, ipc_is_cmd = 1'b0;
    reg  [7:0] ipc_wdata = 8'd0;
    wire [7:0] ipc_rdata;
    wire       ipc_irq_8c, ipc_irq_8f;
    reg        host_nv_wr = 1'b0, host_dirty_clr = 1'b0;
    reg  [3:0] host_nv_addr = 4'd0;
    reg [15:0] host_nv_wdata = 16'd0;
    wire [15:0] host_nv_rdata;
    wire       nvram_dirty;

    nimbus_ipc u_ipc (
        .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
        .io_rd(ipc_rd), .io_wr(ipc_wr), .io_is_cmd(ipc_is_cmd),
        .io_wdata(ipc_wdata), .io_rdata(ipc_rdata),
        .irq_8c_pulse(ipc_irq_8c), .irq_8f_pulse(ipc_irq_8f),
        .host_nv_wr(host_nv_wr), .host_nv_addr(host_nv_addr),
        .host_nv_wdata(host_nv_wdata), .host_nv_rdata(host_nv_rdata),
        .host_dirty_clr(host_dirty_clr), .nvram_dirty(nvram_dirty)
    );

    reg        sio_rd = 1'b0, sio_wr = 1'b0;
    reg  [2:0] sio_addr = 3'd0;
    reg  [7:0] sio_wdata = 8'd0;
    wire [7:0] sio_rdata;
    wire       sio_irq_req, sio_irq_ack;
    wire [7:0] sio_irq_vec;
    reg        cha_push = 1'b0, cha_firq = 1'b1;
    reg  [7:0] cha_data = 8'd0;
    wire       cha_full;
    reg        chb_push = 1'b0, chb_pop = 1'b0;
    reg  [7:0] chb_rx = 8'd0;
    wire       chb_full, chb_empty;
    wire [7:0] chb_tx;

    nimbus_sio u_sio (
        .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
        .io_rd(sio_rd), .io_wr(sio_wr), .io_addr(sio_addr),
        .io_wdata(sio_wdata), .io_rdata(sio_rdata),
        .irq_req(sio_irq_req), .irq_vec(sio_irq_vec), .irq_ack(sio_irq_ack),
        .cha_rx_push(cha_push), .cha_rx_fire_irq(cha_firq), .cha_rx_data(cha_data), .cha_rx_full(cha_full),
        .chb_rx_push(chb_push), .chb_rx_data(chb_rx), .chb_rx_full(chb_full),
        .chb_tx_pop(chb_pop), .chb_tx_data(chb_tx), .chb_tx_empty(chb_empty)
    );

    reg        reg92_wr = 1'b0;
    reg  [7:0] reg92_wdata = 8'd0;
    wire [7:0] reg92_rdata;
    reg        disk_irq = 1'b0, mouse_pulse = 1'b0;
    reg  [7:0] mouse_vec = 8'h88;
    wire       int0_req;
    wire [7:0] int0_vec;
    reg        int0_ack = 1'b0;

    nimbus_irq_ctrl u_irq (
        .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
        .reg92_wr(reg92_wr), .reg92_wdata(reg92_wdata), .reg92_rdata(reg92_rdata),
        .disk_irq_level(disk_irq), .mouse_irq_pulse(mouse_pulse), .mouse_irq_vec(mouse_vec),
        .ipc_irq_8c_pulse(ipc_irq_8c), .ipc_irq_8f_pulse(ipc_irq_8f),
        .sio_irq_req(sio_irq_req), .sio_irq_vec(sio_irq_vec), .sio_irq_ack(sio_irq_ack),
        .int0_req(int0_req), .int0_vec(int0_vec), .int0_ack(int0_ack)
    );

    // ---- 2. Test nimbus_pcb186 (Timers + DMA0/DMA1) ----
    reg         pcb_rd = 1'b0, pcb_wr = 1'b0;
    reg  [7:0]  pcb_addr = 8'd0;
    reg  [15:0] pcb_wdata = 16'd0;
    wire [15:0] pcb_rdata;
    reg         pcb_drq0 = 1'b0, pcb_drq1 = 1'b0, pcb_inta = 1'b0, pcb_dma_ack = 1'b0;
    wire        pcb_int0_ack_u, pcb_cpu_intr, pcb_esc_trap;
    wire [7:0]  pcb_intr_vec;
    wire [9:0]  pcb_rom_base;
    wire        pcb_dma_req, pcb_dma_ch, pcb_dma_sm, pcb_dma_dm, pcb_dma_w;
    wire [19:0] pcb_dma_src, pcb_dma_dst;

    nimbus_pcb186 u_pcb (
        .clk(clk), .rst_n(rst_n), .tmr_tick_2mhz(1'b1),
        .io_rd(pcb_rd), .io_wr(pcb_wr), .io_addr(pcb_addr), .io_wr_data(pcb_wdata), .io_rd_data(pcb_rdata),
        .int0_req(1'b0), .int0_vec(8'h00), .int0_ack(pcb_int0_ack_u), .int3_req(1'b0),
        .drq0(pcb_drq0), .drq1(pcb_drq1),
        .cpu_intr(pcb_cpu_intr), .cpu_inta(pcb_inta), .intr_vec(pcb_intr_vec),
        .rom_base_a19_10(pcb_rom_base), .esc_trap(pcb_esc_trap),
        .dma_req(pcb_dma_req), .dma_ch(pcb_dma_ch), .dma_src_is_mem(pcb_dma_sm),
        .dma_dst_is_mem(pcb_dma_dm), .dma_word(pcb_dma_w),
        .dma_src_addr(pcb_dma_src), .dma_dst_addr(pcb_dma_dst), .dma_ack(pcb_dma_ack), .dma_ack_ch(pcb_dma_ch)
    );

    // ---- 3. Test nimbus_mmu_mem ($0080 banking + 64K ROM + 16K L1 Cache) ----
    reg         mcu80_wr = 1'b0;
    reg  [7:0]  mcu80_wdata = 8'h07;
    wire [7:0]  mcu80_rdata;
    reg         mmu_en = 1'b0, mmu_wr = 1'b0;
    reg  [17:0] mmu_addr = 18'd0;
    reg  [31:0] mmu_wdata = 32'd0;
    reg  [3:0]  mmu_wmask = 4'd0;
    wire [31:0] mmu_rdata;
    wire        mmu_stall;
    reg         hrom_en = 1'b0, hrom_wr = 1'b0;
    reg  [13:0] hrom_addr = 14'd0;
    reg  [31:0] hrom_wdata = 32'd0;
    wire [31:0] hrom_rdata;
    wire        ext_req, ext_we;
    wire [18:0] ext_addr;
    wire [31:0] ext_wdata;
    wire [3:0]  ext_wstrb;
    reg  [31:0] ext_rdata = 32'd0;
    reg         ext_done = 1'b0;

    // Simple behavioral 1.5 MB external RAM (384K x 32-bit)
    reg [31:0] ext_mem [0:393215];
    always @(posedge clk) begin
        ext_done <= 1'b0;
        if (ext_req) begin
            if (ext_we) begin
                if (ext_wstrb[0]) ext_mem[ext_addr][7:0]   <= ext_wdata[7:0];
                if (ext_wstrb[1]) ext_mem[ext_addr][15:8]  <= ext_wdata[15:8];
                if (ext_wstrb[2]) ext_mem[ext_addr][23:16] <= ext_wdata[23:16];
                if (ext_wstrb[3]) ext_mem[ext_addr][31:24] <= ext_wdata[31:24];
            end else begin
                ext_rdata <= ext_mem[ext_addr];
            end
            ext_done <= 1'b1;
        end
    end

    nimbus_mmu_mem u_mmu (
        .clk(clk), .rst_n(rst_n),
        .mcu80_wr(mcu80_wr), .mcu80_wdata(mcu80_wdata), .mcu80_rdata(mcu80_rdata),
        .ram_1536k_en(1'b1), .rom_base_a19_10(10'h3C0),
        .req_en(mmu_en), .req_wr(mmu_wr), .req_dword_addr(mmu_addr),
        .req_wdata(mmu_wdata), .req_wmask(mmu_wmask), .req_rdata(mmu_rdata), .req_stall(mmu_stall),
        .host_rom_en(hrom_en), .host_rom_wr(hrom_wr), .host_rom_addr(hrom_addr),
        .host_rom_wdata(hrom_wdata), .host_rom_rdata(hrom_rdata),
        .ext_req(ext_req), .ext_we(ext_we), .ext_dword_addr(ext_addr),
        .ext_wdata(ext_wdata), .ext_wstrb(ext_wstrb), .ext_rdata(ext_rdata), .ext_done(ext_done)
    );

    task mmu_write32;
        input [17:0] daddr;
        input [31:0] val;
        begin
            while (mmu_stall) @(posedge clk);
            mmu_en <= 1'b1; mmu_wr <= 1'b1; mmu_addr <= daddr; mmu_wdata <= val; mmu_wmask <= 4'hF;
            @(posedge clk);
            mmu_en <= 1'b0; mmu_wr <= 1'b0;
            @(posedge clk);
            while (mmu_stall) @(posedge clk);
        end
    endtask

    task mmu_read32;
        input  [17:0] daddr;
        output [31:0] val;
        begin
            while (mmu_stall) @(posedge clk);
            mmu_en <= 1'b1; mmu_wr <= 1'b0; mmu_addr <= daddr;
            @(posedge clk);
            mmu_en <= 1'b0;
            #1;
            while (mmu_stall) begin
                @(posedge clk);
                #1;
            end
            val = mmu_rdata;
        end
    endtask

    reg [31:0] rval;

    initial begin
        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // --- Test 1: IPC Presence (0xE0 -> 0xE1 + IRQ 0x8C) & NVRAM Read ---
        reg92_wr <= 1'b1; reg92_wdata <= 8'h19; // IPC | Mouse | Disk
        @(posedge clk);
        reg92_wr <= 1'b0;
        @(posedge clk);

        ipc_wr <= 1'b1; ipc_is_cmd <= 1'b1; ipc_wdata <= 8'hE0;
        @(posedge clk);
        ipc_wr <= 1'b0;
        @(posedge clk); #1;
        if (!int0_req || int0_vec !== 8'h8C) begin
            $display("FAIL: IPC presence IRQ expected 0x8C, got req=%b vec=0x%02x", int0_req, int0_vec);
            $finish(1);
        end
        int0_ack <= 1'b1; @(posedge clk); int0_ack <= 1'b0;
        ipc_is_cmd <= 1'b0; #1;
        if (ipc_rdata !== 8'hE1) begin
            $display("FAIL: IPC presence byte expected 0xE1, got 0x%02x", ipc_rdata);
            $finish(1);
        end
        ipc_rd <= 1'b1; @(posedge clk); ipc_rd <= 1'b0;

        // Read default NVRAM word 0 via host port
        host_nv_addr <= 4'd0; #1;
        if (host_nv_rdata !== 16'h7F01) begin
            $display("FAIL: default NVRAM[0] expected 0x7F01, got 0x%04x", host_nv_rdata);
            $finish(1);
        end

        // --- Test 2: Z80-SIO Status-Affects-Vector & Ch B TX/RX ---
        // Set Ch B WR2 = 0x80, Ch B WR1 = 0x04 (status affects vector), Ch A WR1 = 0x18 (RX int)
        sio_wr <= 1'b1; sio_addr <= 3'd6; sio_wdata <= 8'h02; @(posedge clk);
        sio_wdata <= 8'h80; @(posedge clk);
        sio_wdata <= 8'h01; @(posedge clk);
        sio_wdata <= 8'h04; @(posedge clk);
        sio_addr <= 3'd4; sio_wdata <= 8'h01; @(posedge clk);
        sio_wdata <= 8'h18; @(posedge clk);
        sio_wr <= 1'b0; @(posedge clk);

        cha_push <= 1'b1; cha_data <= 8'h1E; @(posedge clk); // XT 'A' make code
        cha_push <= 1'b0; @(posedge clk); #1;
        if (!int0_req || int0_vec !== 8'h8C) begin
            // Ch A RX with WR2=0x80 & status-affects-vector: bit3=1 (ChA), bits2:1=10 (RX) -> 0x8C
            $display("FAIL: SIO ChA RX vector expected 0x8C, got req=%b vec=0x%02x", int0_req, int0_vec);
            $finish(1);
        end
        int0_ack <= 1'b1; @(posedge clk); int0_ack <= 1'b0;
        sio_addr <= 3'd0; #1;
        if (sio_rdata !== 8'h1E) begin
            $display("FAIL: SIO ChA RX data expected 0x1E, got 0x%02x", sio_rdata);
            $finish(1);
        end
        sio_rd <= 1'b1; @(posedge clk); sio_rd <= 1'b0;

        // Issue RETI (0x38 to Ch A ctrl), then reset Ch B (0x18 to Ch B ctrl).
        // Verify shared WR2=0x80 and WR1[2]=1 survive Ch B Channel Reset (prevents INT 00h Divide overflow).
        sio_wr <= 1'b1; sio_addr <= 3'd4; sio_wdata <= 8'h38; @(posedge clk);
        sio_addr <= 3'd6; sio_wdata <= 8'h18; @(posedge clk);
        sio_wr <= 1'b0; @(posedge clk);

        cha_push <= 1'b1; cha_data <= 8'h1F; @(posedge clk);
        cha_push <= 1'b0; @(posedge clk); #1;
        if (!int0_req || int0_vec !== 8'h8C) begin
            $display("FAIL: SIO ChA RX vector after ChB reset expected 0x8C, got req=%b vec=0x%02x", int0_req, int0_vec);
            $finish(1);
        end
        int0_ack <= 1'b1; @(posedge clk); int0_ack <= 1'b0;
        sio_addr <= 3'd0; #1;
        if (sio_rdata !== 8'h1F) begin
            $display("FAIL: SIO ChA RX data after ChB reset expected 0x1F, got 0x%02x", sio_rdata);
            $finish(1);
        end
        sio_rd <= 1'b1; @(posedge clk); sio_rd <= 1'b0;
        sio_wr <= 1'b1; sio_addr <= 3'd4; sio_wdata <= 8'h38; @(posedge clk);
        sio_wr <= 1'b0; @(posedge clk);

        // --- Test 3: PCB186 Hardware DMA1 (DRQ1 synchronized, TC=2, TC IRQ 0x0B) ---
        pcb_wr <= 1'b1;
        pcb_addr <= 8'h36; pcb_wdata <= 16'h0000; @(posedge clk); // Unmask DMA1 IRQ
        pcb_addr <= 8'hD0; pcb_wdata <= 16'h040E; @(posedge clk); // SRC=0x0040E (FDC IO)
        pcb_addr <= 8'hD2; pcb_wdata <= 16'h0000; @(posedge clk);
        pcb_addr <= 8'hD4; pcb_wdata <= 16'h1000; @(posedge clk); // DST=0x01000 (RAM)
        pcb_addr <= 8'hD6; pcb_wdata <= 16'h0000; @(posedge clk);
        pcb_addr <= 8'hD8; pcb_wdata <= 16'h0002; @(posedge clk); // TC=2
        // DST=MEM(15), DINC(13), SRC=IO(0), TC_STOP(9), INT(8), SYN=01(6), CHG(2), START(1), BYTE(0)
        pcb_addr <= 8'hDA; pcb_wdata <= 16'hA346; @(posedge clk);
        pcb_wr <= 1'b0;
        @(posedge clk); #1;
        if (pcb_dma_req !== 1'b0) begin $display("FAIL: DMA1 fired without DRQ1"); $finish(1); end
        pcb_drq1 <= 1'b1; @(posedge clk); #1;
        if (!pcb_dma_req || !pcb_dma_ch || pcb_dma_dst !== 20'h01000) begin
            $display("FAIL: DMA1 req mismatch req=%b ch=%b dst=0x%05x", pcb_dma_req, pcb_dma_ch, pcb_dma_dst);
            $finish(1);
        end
        pcb_dma_ack <= 1'b1; @(posedge clk); // xfer 1
        pcb_dma_ack <= 1'b1; @(posedge clk); // xfer 2 -> TC=0, stop + IRQ 0x0B
        pcb_dma_ack <= 1'b0; pcb_drq1 <= 1'b0;
        @(posedge clk); #1;
        if (!pcb_cpu_intr || pcb_intr_vec !== 8'h0B) begin
            $display("FAIL: DMA1 TC IRQ expected 0x0B, got intr=%b vec=0x%02x", pcb_cpu_intr, pcb_intr_vec);
            $finish(1);
        end

        // --- Test 4: MMU $0080 Banking, 64 KB BIOS ROM BRAM & 16 KB L1 Cache ---
        // Wait for cache tag clear to finish
        while (mmu_stall) @(posedge clk);

        // Load a word into BIOS ROM BRAM via host port & read at F0000 (dword 0x3C000)
        hrom_en <= 1'b1; hrom_wr <= 1'b1; hrom_addr <= 14'h3FFC; hrom_wdata <= 32'hBAF038B8;
        @(posedge clk);
        hrom_en <= 1'b0; hrom_wr <= 1'b0;
        @(posedge clk);
        mmu_read32(18'h3FFFC, rval);
        if (rval !== 32'hBAF038B8) begin
            $display("FAIL: BIOS ROM read expected 0xBAF038B8, got 0x%08x", rval);
            $finish(1);
        end

        // Switch $0080 to 0x1F (linear Bank0 0..512K, Bank1 512K..960K)
        mcu80_wr <= 1'b1; mcu80_wdata <= 8'h1F; @(posedge clk); mcu80_wr <= 1'b0; @(posedge clk);
        mmu_write32(18'h00010, 32'h11223344); // Bank 0
        mmu_write32(18'h20010, 32'h55667788); // Bank 1
        mmu_read32 (18'h00010, rval);
        if (rval !== 32'h11223344) begin $display("FAIL: Bank0 read 0x%08x", rval); $finish(1); end
        // Re-read same word (cache hit!)
        mmu_read32 (18'h00010, rval);
        if (rval !== 32'h11223344) begin $display("FAIL: Bank0 L1 hit 0x%08x", rval); $finish(1); end

        // Switch $0080 to 0x0F (swap Bank 0 <-> Bank 1)
        mcu80_wr <= 1'b1; mcu80_wdata <= 8'h0F; @(posedge clk); mcu80_wr <= 1'b0; @(posedge clk);
        mmu_read32 (18'h00010, rval);
        if (rval !== 32'h55667788) begin
            $display("FAIL: $0080=0x0F bank swap expected 0x55667788, got 0x%08x", rval);
            $finish(1);
        end

        // --- Test 5: PCB Poll Register ($FF24/$FF26) and soft_rst behavior ---
        pcb_rd <= 1'b1; pcb_addr <= 8'h26; #1;
        if (pcb_rdata !== 16'h800B) begin
            $display("FAIL: PCB $FF26 expected 0x800B, got 0x%04x", pcb_rdata);
            $finish(1);
        end
        pcb_addr <= 8'h24; #1;
        if (pcb_rdata !== 16'h800B) begin
            $display("FAIL: PCB $FF24 expected 0x800B, got 0x%04x", pcb_rdata);
            $finish(1);
        end
        @(posedge clk);
        pcb_rd <= 1'b0;
        pcb_wr <= 1'b1; pcb_addr <= 8'h22; pcb_wdata <= 16'h8000; @(posedge clk); pcb_wr <= 1'b0;
        @(posedge clk); #1;
        if (pcb_cpu_intr) begin
            $display("FAIL: PCB EOI did not clear DMA1 IRQ");
            $finish(1);
        end

        // Write a test word to NVRAM and assert soft_rst.
        host_nv_wr <= 1'b1; host_nv_addr <= 4'd4; host_nv_wdata <= 16'h1234; @(posedge clk);
        host_nv_wr <= 1'b0;
        reg92_wr <= 1'b1; reg92_wdata <= 8'h19; @(posedge clk); reg92_wr <= 1'b0;
        soft_rst <= 1'b1; @(posedge clk); soft_rst <= 1'b0; @(posedge clk); #1;
        if (reg92_rdata !== 8'h00) begin
            $display("FAIL: soft_rst did not clear reg92");
            $finish(1);
        end
        host_nv_addr <= 4'd4; #1;
        if (host_nv_rdata !== 16'h1234) begin
            $display("FAIL: soft_rst corrupted NVRAM word 4: 0x%04x", host_nv_rdata);
            $finish(1);
        end

        $display("PASS: PanoNimbus M1 unit test (IPC/NVRAM + Z80-SIO + $0092 IRQ + PCB186 HW DMA1/$FF24 + $0080 MMU/L1 Cache + soft_rst)");
        $finish(0);
    end
endmodule
