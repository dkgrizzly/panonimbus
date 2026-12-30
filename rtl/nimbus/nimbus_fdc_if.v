// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — Drive/DMA Latch ($0400) & WD2793 Floppy Disk Controller ($0408-$040F)
// Features a 512 B dual-port sector buffer BRAM, hardware DRQ wired to 80186 DMA1,
// and a clean sector-request doorbell to the Hazard3 block server (PCM/raw .img).

`timescale 1ns / 1ps

module nimbus_fdc_if (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       soft_rst,

    // Nimbus CPU / DMA1 I/O interface ($0400 latch, $0408-$040F WD2793)
    input  wire       io_rd,
    input  wire       io_wr,
    input  wire       io_is_400,       // 1=$0400 drive/DMA latch, 0=$0408-$040F FDC
    input  wire [1:0] io_reg,          // 0=Status/Cmd, 1=Track, 2=Sector, 3=Data
    input  wire [7:0] io_wdata,
    output reg  [7:0] io_rdata,

    // Drive latch & DMA1/IRQ outputs
    output reg  [7:0] reg400,          // [0]=drv0, [1]=drv1, [4]=side, [5]=motor, [6]=sasi_dma, [7]=fdc_dma
    output wire       fdc_irq,
    output wire       fdc_drq,         // Active DRQ gated by reg400[7] for 80186 DMA1
    output wire       fdc_motor_on,
    output wire       fdc_cur_present,

    // Hazard3 Host Block Server Doorbell & 512 B Sector Buffer Port
    input  wire [1:0] host_drv_present,// bit0=Drive A mounted, bit1=Drive B mounted
    input  wire [1:0] host_drv_wp,     // Write-protect flags
    output reg        host_req,        // High while waiting for Hazard3 to read/write 512 B sector
    output reg        host_req_wr,     // 0=Read sector into BRAM, 1=Write sector from BRAM
    output reg        host_req_drv,    // 0=A:, 1=B:
    output reg        host_req_side,
    output reg  [7:0] host_req_track,
    output reg  [7:0] host_req_sector, // 1-based sector ID (1..9)
    input  wire       host_done,       // 1-cycle pulse from Hazard3 when BRAM transfer complete
    input  wire       host_err,        // 1=RNF / CRC error

    // Dual-Port 512 B Sector Buffer (Hazard3 side)
    input  wire       buf_host_wr,
    input  wire [8:0] buf_host_addr,
    input  wire [7:0] buf_host_wdata,
    output wire [7:0] buf_host_rdata
);

    // 512-byte sector buffer (single unified write block for ISE BRAM inference)
    reg [7:0] sec_buf [0:511];
    assign buf_host_rdata = sec_buf[buf_host_addr];

    wire fdc_cpu_buf_wr = io_wr && !io_is_400 && (io_reg == 2'd3) && (st == F_WR_XFER) && drq_r;
    reg [7:0] id_field [0:5];

    always @(posedge clk) begin
        if (buf_host_wr)
            sec_buf[buf_host_addr] <= buf_host_wdata;
        else if (fdc_cpu_buf_wr)
            sec_buf[byte_idx[8:0]] <= io_wdata;
    end

    wire cur_drv   = reg400[1]; // Bit 1 = drive B, bit 0 = drive A
    wire cur_side  = reg400[4];
    wire cur_motor = reg400[5];

    assign fdc_motor_on    = cur_motor;
    assign fdc_cur_present = cur_drv ? host_drv_present[1] : host_drv_present[0];
    wire   cur_wp          = cur_drv ? host_drv_wp[1]      : host_drv_wp[0];

    localparam [2:0]
        F_IDLE       = 3'd0,
        F_RD_WAIT    = 3'd1,
        F_RD_XFER    = 3'd2,
        F_WR_XFER    = 3'd3,
        F_WR_WAIT    = 3'd4,
        F_RD_ADDR    = 3'd5;

    reg [2:0]  st;
    reg [7:0]  track_reg;
    reg [7:0]  sector_reg;
    reg [7:0]  data_reg;
    reg [7:0]  status_reg;
    reg        step_dir;       // 1=in (inc), 0=out (dec)
    reg        multi_sec;
    reg        irq_r;
    reg        drq_r;
    reg [9:0]  byte_idx;
    reg [7:0]  phys_track [0:1];

    assign fdc_irq = irq_r;
    assign fdc_drq = drq_r && reg400[7];

    wire not_ready = !(fdc_cur_present && cur_motor);
    wire [7:0] status_live = {not_ready, status_reg[6:2], drq_r, (st != F_IDLE)};

    always @(*) begin
        if (io_is_400) begin
            io_rdata = reg400;
        end else begin
            case (io_reg)
                2'd0: io_rdata = status_live;
                2'd1: io_rdata = track_reg;
                2'd2: io_rdata = sector_reg;
                2'd3: io_rdata = (st == F_RD_XFER) ? sec_buf[byte_idx[8:0]] :
                                 (st == F_RD_ADDR) ? id_field[byte_idx[2:0]] : data_reg;
            endcase
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg400          <= 8'h00;
            st              <= F_IDLE;
            track_reg       <= 8'd0;
            sector_reg      <= 8'd1;
            data_reg        <= 8'd0;
            status_reg      <= 8'h04; // TRACK0
            step_dir        <= 1'b1;
            multi_sec       <= 1'b0;
            irq_r           <= 1'b0;
            drq_r           <= 1'b0;
            byte_idx        <= 10'd0;
            phys_track[0]   <= 8'd0;
            phys_track[1]   <= 8'd0;
            host_req        <= 1'b0;
            host_req_wr     <= 1'b0;
            host_req_drv    <= 1'b0;
            host_req_side   <= 1'b0;
            host_req_track  <= 8'd0;
            host_req_sector <= 8'd1;
        end else if (soft_rst) begin
            reg400          <= 8'h00;
            st              <= F_IDLE;
            track_reg       <= 8'd0;
            sector_reg      <= 8'd1;
            data_reg        <= 8'd0;
            status_reg      <= 8'h04; // TRACK0
            step_dir        <= 1'b1;
            multi_sec       <= 1'b0;
            irq_r           <= 1'b0;
            drq_r           <= 1'b0;
            byte_idx        <= 10'd0;
            phys_track[0]   <= 8'd0;
            phys_track[1]   <= 8'd0;
            host_req        <= 1'b0;
            host_req_wr     <= 1'b0;
            host_req_drv    <= 1'b0;
            host_req_side   <= 1'b0;
            host_req_track  <= 8'd0;
            host_req_sector <= 8'd1;
        end else begin
            // Reading Status clears IRQ
            if (io_rd && !io_is_400 && io_reg == 2'd0)
                irq_r <= 1'b0;

            // Reading Data during READ_SECTOR / READ_ADDRESS advances byte pointer
            if (io_rd && !io_is_400 && io_reg == 2'd3 && drq_r) begin
                if (st == F_RD_XFER) begin
                    if (byte_idx == 10'd511) begin
                        drq_r <= 1'b0;
                        if (multi_sec && sector_reg < 8'd9) begin
                            sector_reg      <= sector_reg + 8'd1;
                            host_req        <= 1'b1;
                            host_req_wr     <= 1'b0;
                            host_req_drv    <= cur_drv;
                            host_req_side   <= cur_side;
                            host_req_track  <= track_reg;
                            host_req_sector <= sector_reg + 8'd1;
                            st              <= F_RD_WAIT;
                        end else begin
                            status_reg <= 8'h00;
                            irq_r      <= 1'b1;
                            st         <= F_IDLE;
                        end
                    end else begin
                        byte_idx <= byte_idx + 10'd1;
                    end
                end else if (st == F_RD_ADDR) begin
                    if (byte_idx == 10'd5) begin
                        drq_r      <= 1'b0;
                        status_reg <= 8'h00;
                        irq_r      <= 1'b1;
                        st         <= F_IDLE;
                    end else begin
                        byte_idx <= byte_idx + 10'd1;
                    end
                end
            end

            // Host completion handshake
            if (st == F_RD_WAIT && host_done) begin
                host_req <= 1'b0;
                if (host_err) begin
                    status_reg <= 8'h10; // Record Not Found
                    irq_r      <= 1'b1;
                    st         <= F_IDLE;
                end else begin
                    byte_idx <= 10'd0;
                    drq_r    <= 1'b1;
                    st       <= F_RD_XFER;
                end
            end else if (st == F_WR_WAIT && host_done) begin
                host_req <= 1'b0;
                if (host_err) begin
                    status_reg <= 8'h10;
                    irq_r      <= 1'b1;
                    st         <= F_IDLE;
                end else if (multi_sec && sector_reg < 8'd9) begin
                    sector_reg <= sector_reg + 8'd1;
                    byte_idx   <= 10'd0;
                    drq_r      <= 1'b1;
                    st         <= F_WR_XFER;
                end else begin
                    status_reg <= 8'h00;
                    irq_r      <= 1'b1;
                    st         <= F_IDLE;
                end
            end

            // CPU / DMA1 Writes
            if (io_wr) begin
                if (io_is_400) begin
                    reg400 <= io_wdata;
                end else begin
                    case (io_reg)
                        2'd0: begin // WD2793 Command
                            if (io_wdata[7:4] == 4'hD) begin
                                // Type IV: Force Interrupt
                                st         <= F_IDLE;
                                host_req   <= 1'b0;
                                drq_r      <= 1'b0;
                                status_reg <= (phys_track[cur_drv] == 8'd0) ? 8'h04 : 8'h00;
                                if (io_wdata[3:0] != 4'd0)
                                    irq_r <= 1'b1;
                            end else if (st == F_IDLE) begin
                                irq_r <= 1'b0;
                                case (io_wdata[7:4])
                                    4'h0: begin // Restore
                                        phys_track[cur_drv] <= 8'd0;
                                        track_reg           <= 8'd0;
                                        status_reg          <= 8'h04; // TRACK0
                                        irq_r               <= 1'b1;
                                    end
                                    4'h1: begin // Seek
                                        phys_track[cur_drv] <= data_reg;
                                        track_reg           <= data_reg;
                                        status_reg          <= (data_reg == 8'd0) ? 8'h04 : 8'h00;
                                        irq_r               <= 1'b1;
                                    end
                                    4'h2, 4'h3: begin // Step
                                        if (step_dir) begin
                                            if (phys_track[cur_drv] < 8'd82)
                                                phys_track[cur_drv] <= phys_track[cur_drv] + 8'd1;
                                            if (io_wdata[4] && track_reg < 8'd82)
                                                track_reg <= track_reg + 8'd1;
                                            status_reg <= 8'h00;
                                        end else begin
                                            if (phys_track[cur_drv] > 8'd0)
                                                phys_track[cur_drv] <= phys_track[cur_drv] - 8'd1;
                                            if (io_wdata[4] && track_reg > 8'd0)
                                                track_reg <= track_reg - 8'd1;
                                            status_reg <= (phys_track[cur_drv] <= 8'd1) ? 8'h04 : 8'h00;
                                        end
                                        irq_r <= 1'b1;
                                    end
                                    4'h4, 4'h5: begin // Step In
                                        step_dir <= 1'b1;
                                        if (phys_track[cur_drv] < 8'd82)
                                            phys_track[cur_drv] <= phys_track[cur_drv] + 8'd1;
                                        if (io_wdata[4] && track_reg < 8'd82)
                                            track_reg <= track_reg + 8'd1;
                                        status_reg <= 8'h00;
                                        irq_r      <= 1'b1;
                                    end
                                    4'h6, 4'h7: begin // Step Out
                                        step_dir <= 1'b0;
                                        if (phys_track[cur_drv] > 8'd0)
                                            phys_track[cur_drv] <= phys_track[cur_drv] - 8'd1;
                                        if (io_wdata[4] && track_reg > 8'd0)
                                            track_reg <= track_reg - 8'd1;
                                        status_reg <= (phys_track[cur_drv] <= 8'd1) ? 8'h04 : 8'h00;
                                        irq_r      <= 1'b1;
                                    end
                                    4'h8, 4'h9: begin // Read Sector (single / multi)
                                        if (!fdc_cur_present) begin
                                            status_reg <= 8'h10; // RNF
                                            irq_r      <= 1'b1;
                                        end else begin
                                            multi_sec       <= io_wdata[4];
                                            status_reg      <= 8'h00;
                                            host_req        <= 1'b1;
                                            host_req_wr     <= 1'b0;
                                            host_req_drv    <= cur_drv;
                                            host_req_side   <= cur_side;
                                            host_req_track  <= track_reg;
                                            host_req_sector <= sector_reg;
                                            st              <= F_RD_WAIT;
                                        end
                                    end
                                    4'hA, 4'hB: begin // Write Sector (single / multi)
                                        if (!fdc_cur_present) begin
                                            status_reg <= 8'h10;
                                            irq_r      <= 1'b1;
                                        end else if (cur_wp) begin
                                            status_reg <= 8'h40; // Write Protected
                                            irq_r      <= 1'b1;
                                        end else begin
                                            multi_sec  <= io_wdata[4];
                                            status_reg <= 8'h00;
                                            byte_idx   <= 10'd0;
                                            drq_r      <= 1'b1;
                                            st         <= F_WR_XFER;
                                        end
                                    end
                                    4'hC: begin // Read Address
                                        if (!fdc_cur_present) begin
                                            status_reg <= 8'h10;
                                            irq_r      <= 1'b1;
                                        end else begin
                                            id_field[0] <= phys_track[cur_drv];
                                            id_field[1] <= {7'd0, cur_side};
                                            id_field[2] <= sector_reg;
                                            id_field[3] <= 8'h02; // 512 B/sec
                                            id_field[4] <= 8'h00;
                                            id_field[5] <= 8'h00;
                                            byte_idx    <= 10'd0;
                                            drq_r       <= 1'b1;
                                            st          <= F_RD_ADDR;
                                        end
                                    end
                                    default: begin
                                        status_reg <= 8'h00;
                                        irq_r      <= 1'b1;
                                    end
                                endcase
                            end
                        end
                        2'd1: track_reg  <= io_wdata;
                        2'd2: sector_reg <= io_wdata;
                        2'd3: begin
                            data_reg <= io_wdata;
                            if (st == F_WR_XFER && drq_r) begin
                                if (byte_idx == 10'd511) begin
                                    drq_r           <= 1'b0;
                                    host_req        <= 1'b1;
                                    host_req_wr     <= 1'b1;
                                    host_req_drv    <= cur_drv;
                                    host_req_side   <= cur_side;
                                    host_req_track  <= track_reg;
                                    host_req_sector <= sector_reg;
                                    st              <= F_WR_WAIT;
                                end else begin
                                    byte_idx <= byte_idx + 10'd1;
                                end
                            end
                        end
                    endcase
                end
            end
        end
    end
endmodule
