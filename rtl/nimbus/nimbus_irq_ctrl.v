// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — Port $0092 Interrupt Enable Latch & External Cascade IRQ Arbiter
// Arbitrates Disk (0x80), Mouse (0x88-0x8B), 8031 IPC (0x8C/0x8F), and Z80-SIO vectors
// onto the 80186 INT0 cascade interface without losing concurrent edge events.

`timescale 1ns / 1ps

module nimbus_irq_ctrl (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       soft_rst,

    // Port $0092 CPU I/O interface
    input  wire       reg92_wr,
    input  wire [7:0] reg92_wdata,
    output reg  [7:0] reg92_rdata,

    // Peripheral IRQ sources
    input  wire       disk_irq_level,   // FDC or SASI active level (edge-detected -> 0x80)
    input  wire       mouse_irq_pulse,  // 1-cycle pulse from nimbus_mouse_js
    input  wire [7:0] mouse_irq_vec,    // 0x88, 0x89, 0x8A, or 0x8B
    input  wire       ipc_irq_8c_pulse, // 1-cycle pulse from nimbus_ipc (command ack)
    input  wire       ipc_irq_8f_pulse, // 1-cycle pulse from nimbus_ipc (data ready)
    input  wire       sio_irq_req,      // Level request from nimbus_sio
    input  wire [7:0] sio_irq_vec,      // Vector from nimbus_sio
    output wire       sio_irq_ack,      // 1-cycle ack pulse back to nimbus_sio

    // Cascade INT0 handshake to nimbus_pcb186
    output wire       int0_req,
    output wire [7:0] int0_vec,
    input  wire       int0_ack
);

    reg disk_irq_prev;
    reg pend_disk;
    reg pend_ipc_8c;
    reg pend_ipc_8f;

    // Small 8-entry FIFO for mouse quadrature vectors so bursts never drop
    reg [7:0] mouse_fifo [0:7];
    reg [2:0] mf_rd, mf_wr;
    reg [3:0] mf_cnt;

    wire disk_en  = reg92_rdata[0];
    wire mouse_en = reg92_rdata[3];
    wire ipc_en   = reg92_rdata[4];

    wire disk_active_now = disk_en && disk_irq_level;
    wire disk_rise       = disk_active_now && !disk_irq_prev;

    wire hit_ipc_8c = pend_ipc_8c;
    wire hit_ipc_8f = !hit_ipc_8c && pend_ipc_8f;
    wire hit_disk   = !hit_ipc_8c && !hit_ipc_8f && pend_disk;
    wire hit_sio    = !hit_ipc_8c && !hit_ipc_8f && !hit_disk && sio_irq_req;
    wire hit_mouse  = !hit_ipc_8c && !hit_ipc_8f && !hit_disk && !hit_sio && (mf_cnt != 4'd0);

    assign int0_req    = hit_ipc_8c || hit_ipc_8f || hit_disk || hit_sio || hit_mouse;
    assign int0_vec    = hit_ipc_8c ? 8'h8C :
                         hit_ipc_8f ? 8'h8F :
                         hit_disk   ? 8'h80 :
                         hit_sio    ? sio_irq_vec :
                                      mouse_fifo[mf_rd];
    assign sio_irq_ack = int0_ack && hit_sio;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg92_rdata   <= 8'h00;
            disk_irq_prev <= 1'b0;
            pend_disk     <= 1'b0;
            pend_ipc_8c   <= 1'b0;
            pend_ipc_8f   <= 1'b0;
            mf_rd         <= 3'd0;
            mf_wr         <= 3'd0;
            mf_cnt        <= 4'd0;
        end else if (soft_rst) begin
            reg92_rdata   <= 8'h00;
            disk_irq_prev <= 1'b0;
            pend_disk     <= 1'b0;
            pend_ipc_8c   <= 1'b0;
            pend_ipc_8f   <= 1'b0;
            mf_rd         <= 3'd0;
            mf_wr         <= 3'd0;
            mf_cnt        <= 4'd0;
        end else begin
            if (reg92_wr)
                reg92_rdata <= reg92_wdata;

            disk_irq_prev <= disk_active_now;

            // Latch / clear pending edge events
            if (int0_ack && hit_ipc_8c)
                pend_ipc_8c <= 1'b0;
            if (ipc_en && ipc_irq_8c_pulse)
                pend_ipc_8c <= 1'b1;

            if (int0_ack && hit_ipc_8f)
                pend_ipc_8f <= 1'b0;
            if (ipc_en && ipc_irq_8f_pulse)
                pend_ipc_8f <= 1'b1;

            if (int0_ack && hit_disk)
                pend_disk <= 1'b0;
            if (disk_rise)
                pend_disk <= 1'b1;

            // Mouse vector FIFO push/pop
            if (!mouse_en) begin
                mf_rd  <= 3'd0;
                mf_wr  <= 3'd0;
                mf_cnt <= 4'd0;
            end else begin
                case ({(mouse_irq_pulse && (mf_cnt < 4'd8)), (int0_ack && hit_mouse)})
                    2'b10: begin
                        mouse_fifo[mf_wr] <= mouse_irq_vec;
                        mf_wr             <= mf_wr + 3'd1;
                        mf_cnt            <= mf_cnt + 4'd1;
                    end
                    2'b01: begin
                        mf_rd  <= mf_rd + 3'd1;
                        mf_cnt <= mf_cnt - 4'd1;
                    end
                    2'b11: begin
                        mouse_fifo[mf_wr] <= mouse_irq_vec;
                        mf_wr             <= mf_wr + 3'd1;
                        mf_rd             <= mf_rd + 3'd1;
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
