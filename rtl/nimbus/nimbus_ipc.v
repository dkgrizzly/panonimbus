// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — 8031 IPC HLE FSM ($00C0/$00C2) & 16-Word ER59256 NVRAM
// Implements the RM Nimbus BIOS IPC protocol (presence 0xE1, NVRAM word read/write,
// and command/data cascade IRQs 0x8C/0x8F) with Hazard3 host persistence port.

`timescale 1ns / 1ps

module nimbus_ipc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,

    // Nimbus CPU I/O interface ($00C0=Data, $00C2=Cmd/Status)
    input  wire        io_rd,
    input  wire        io_wr,
    input  wire        io_is_cmd,     // 0=$00C0, 1=$00C2
    input  wire [7:0]  io_wdata,
    output reg  [7:0]  io_rdata,

    // Cascade IRQ pulses -> nimbus_irq_ctrl
    output reg         irq_8c_pulse,
    output reg         irq_8f_pulse,

    // Hazard3 Host NVRAM Read/Write & Dirty Persistence Interface
    input  wire        host_nv_wr,
    input  wire [3:0]  host_nv_addr,
    input  wire [15:0] host_nv_wdata,
    output wire [15:0] host_nv_rdata,
    input  wire        host_dirty_clr,
    output reg         nvram_dirty
);

    // 16 x 16-bit ER59256 NVRAM
    reg [15:0] nvram [0:15];
    assign host_nv_rdata = nvram[host_nv_addr];

    // 4-byte RX queue ($00C0 reads)
    reg [7:0] rx_q [0:3];
    reg [1:0] rx_rd, rx_wr;
    reg [2:0] rx_cnt;

    reg [7:0] ipc_cmd;
    reg [7:0] ipc_arg;
    reg [2:0] ipc_state;
    reg [3:0] nv_word_idx;

    wire is_nvram = (ipc_cmd[4:0] == 5'h1F);

    always @(*) begin
        if (io_is_cmd)
            io_rdata = (rx_cnt != 3'd0) ? 8'h04 : 8'h00; // bit 2 = BYTE_AVAIL
        else
            io_rdata = (rx_cnt != 3'd0) ? rx_q[rx_rd] : 8'h00;
    end

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_8c_pulse <= 1'b0;
            irq_8f_pulse <= 1'b0;
            rx_rd        <= 2'd0;
            rx_wr        <= 2'd0;
            rx_cnt       <= 3'd0;
            ipc_cmd      <= 8'h00;
            ipc_arg      <= 8'h00;
            ipc_state    <= 3'd0;
            nv_word_idx  <= 4'd0;
            nvram_dirty  <= 1'b0;

            // Default ER59256 NVRAM with valid checksum.
            for (i = 0; i < 16; i = i + 1)
                nvram[i] <= 16'h0000;
            nvram[0]  <= 16'h7F01; // Byte 0=0x01, Byte 1=0x7F
            nvram[1]  <= 16'hEB01; // Byte 2=0x01, Byte 3=0xEB (Color|80-col|Cursor|Wrap|Sound)
            nvram[2]  <= 16'h04E8; // Set IF=2 internal floppies and 9600 8N1 serial defaults.
            nvram[3]  <= 16'h2001; // Set IW=1 internal Winchester and BIOS check bits 15:13=1.
            // Sum of bytes 0..25 is 0x279 (low byte 0x79). Complement is 0x86.
            nvram[13] <= 16'h8600;
        end else if (soft_rst) begin
            // Reset IPC state. Keep NVRAM contents.
            irq_8c_pulse <= 1'b0;
            irq_8f_pulse <= 1'b0;
            rx_rd        <= 2'd0;
            rx_wr        <= 2'd0;
            rx_cnt       <= 3'd0;
            ipc_cmd      <= 8'h00;
            ipc_arg      <= 8'h00;
            ipc_state    <= 3'd0;
            nv_word_idx  <= 4'd0;
            if (host_dirty_clr)
                nvram_dirty <= 1'b0;
            if (host_nv_wr)
                nvram[host_nv_addr] <= host_nv_wdata;
        end else begin
            irq_8c_pulse <= 1'b0;
            irq_8f_pulse <= 1'b0;

            if (host_dirty_clr)
                nvram_dirty <= 1'b0;

            if (host_nv_wr)
                nvram[host_nv_addr] <= host_nv_wdata;

            // CPU read from $00C0 pops RX FIFO
            if (io_rd && !io_is_cmd && (rx_cnt != 3'd0)) begin
                rx_rd  <= rx_rd + 2'd1;
                rx_cnt <= rx_cnt - 3'd1;
            end

            // CPU write to $00C2 (Command)
            if (io_wr && io_is_cmd) begin
                ipc_cmd   <= io_wdata;
                rx_rd     <= 2'd0;
                rx_wr     <= 2'd0;
                rx_cnt    <= 3'd0;
                ipc_state <= 3'd0;
                if (io_wdata == 8'hFF) begin
                    irq_8c_pulse <= 1'b1;
                end else begin
                    case (io_wdata[7:5])
                        3'd7: begin // 0xE0..0xFE presence query -> 0xE1
                            rx_q[0]      <= 8'hE1;
                            rx_wr        <= 2'd1;
                            rx_cnt       <= 3'd1;
                            irq_8c_pulse <= 1'b1;
                        end
                        3'd1: begin // 0x20..0x3F write (subreg, val) -> status
                            ipc_state    <= 3'd1;
                            irq_8c_pulse <= 1'b1;
                        end
                        3'd2: begin // 0x40..0x5F read (subreg) -> (val, status)
                            ipc_state    <= 3'd3;
                            irq_8c_pulse <= 1'b1;
                        end
                        3'd5: begin // 0xA0..0xBF write (byte) -> status
                            ipc_state    <= 3'd4;
                            irq_8c_pulse <= 1'b1;
                        end
                        3'd6: begin // 0xC0..0xDF read (byte, status)
                            rx_q[0]      <= 8'h00;
                            rx_q[1]      <= 8'h00;
                            rx_wr        <= 2'd2;
                            rx_cnt       <= 3'd2;
                            irq_8c_pulse <= 1'b1;
                            irq_8f_pulse <= 1'b1;
                        end
                        default: begin
                            irq_8c_pulse <= 1'b1;
                        end
                    endcase
                end
            end

            // CPU write to $00C0 (Data)
            if (io_wr && !io_is_cmd) begin
                case (ipc_state)
                    3'd1: begin
                        ipc_arg   <= io_wdata;
                        ipc_state <= 3'd2;
                    end
                    3'd2: begin
                        if (is_nvram) begin
                            if (ipc_arg == 8'd5) begin
                                nv_word_idx <= io_wdata[3:0];
                            end else if (ipc_arg == 8'd6) begin
                                nvram[nv_word_idx][7:0] <= io_wdata;
                                nvram_dirty             <= 1'b1;
                            end else if (ipc_arg == 8'd7) begin
                                nvram[nv_word_idx][15:8] <= io_wdata;
                                nvram_dirty              <= 1'b1;
                            end
                        end
                        rx_q[rx_wr]  <= 8'h00;
                        rx_wr        <= rx_wr + 2'd1;
                        rx_cnt       <= rx_cnt + 3'd1;
                        ipc_state    <= 3'd0;
                        irq_8f_pulse <= 1'b1;
                    end
                    3'd3: begin
                        if (is_nvram && io_wdata == 8'd6)
                            rx_q[rx_wr] <= nvram[nv_word_idx][7:0];
                        else if (is_nvram && io_wdata == 8'd7)
                            rx_q[rx_wr] <= nvram[nv_word_idx][15:8];
                        else
                            rx_q[rx_wr] <= 8'h00;
                        rx_q[rx_wr + 2'd1] <= 8'h00;
                        rx_wr              <= rx_wr + 2'd2;
                        rx_cnt             <= rx_cnt + 3'd2;
                        ipc_state          <= 3'd0;
                        irq_8f_pulse       <= 1'b1;
                    end
                    3'd4: begin
                        rx_q[rx_wr]  <= 8'h00;
                        rx_wr        <= rx_wr + 2'd1;
                        rx_cnt       <= rx_cnt + 3'd1;
                        ipc_state    <= 3'd0;
                        irq_8f_pulse <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
