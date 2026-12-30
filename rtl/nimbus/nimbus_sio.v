// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — Zilog Z80-SIO/2 Dual Serial Controller ($00F0-$00F7)
// Port map: $00F0=ChA Data, $00F2=ChB Data, $00F4=ChA Ctrl, $00F6=ChB Ctrl.
// Ch A carries XT Set-1 keyboard scancodes; Ch B bridges to Hazard3 Ethernet/Serial.

`timescale 1ns / 1ps

module nimbus_sio (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       soft_rst,

    // Nimbus CPU I/O interface ($00F0-$00F7)
    input  wire       io_rd,
    input  wire       io_wr,
    input  wire [2:0] io_addr,      // cpu_addr[2:0]: bit2=ctrl(!data), bit1=ChB(!ChA)
    input  wire [7:0] io_wdata,
    output reg  [7:0] io_rdata,

    // Cascade IRQ interface -> nimbus_irq_ctrl
    output wire       irq_req,
    output wire [7:0] irq_vec,
    input  wire       irq_ack,

    // Host Channel A RX injection (USB HID / DDC2 KVM / AY-3-8910 bit-bang reply)
    input  wire       cha_rx_push,
    input  wire       cha_rx_fire_irq,
    input  wire [7:0] cha_rx_data,
    output wire       cha_rx_full,

    // Host Channel B RX/TX stream (Hazard3 Serial-over-TCP / RM-Net bridge)
    input  wire       chb_rx_push,
    input  wire [7:0] chb_rx_data,
    output wire       chb_rx_full,
    input  wire       chb_tx_pop,
    output wire [7:0] chb_tx_data,
    output wire       chb_tx_empty
);

    wire is_ctrl = io_addr[2];
    wire is_chb  = io_addr[1];

    // Per-channel registers (WR0..WR7)
    reg [7:0] wr_a [0:7];
    reg [7:0] wr_b [0:7];
    reg [2:0] ptr_a, ptr_b;
    reg       rx_irq_a, tx_irq_a, in_svc_a;
    reg       rx_irq_b, tx_irq_b, in_svc_b;

    // 64-byte FIFOs
    reg [7:0] rxf_a [0:63];
    reg [5:0] rxa_rd, rxa_wr;
    reg [6:0] rxa_cnt;

    reg [7:0] rxf_b [0:63];
    reg [5:0] rxb_rd, rxb_wr;
    reg [6:0] rxb_cnt;

    reg [7:0] txf_b [0:63];
    reg [5:0] txb_rd, txb_wr;
    reg [6:0] txb_cnt;

    assign cha_rx_full  = (rxa_cnt >= 7'd64);
    assign chb_rx_full  = (rxb_cnt >= 7'd64);
    assign chb_tx_empty = (txb_cnt == 7'd0);
    assign chb_tx_data  = (txb_cnt != 7'd0) ? txf_b[txb_rd] : 8'h00;

    // Priority & status-affects-vector encoding (matches portable-acorn sio2_z80.cpp)
    wire any_in_svc = in_svc_a || in_svc_b;
    wire ch_a_pend  = rx_irq_a || tx_irq_a;
    wire ch_b_pend  = rx_irq_b || tx_irq_b;
    wire status_aff = wr_b[1][2];

    wire [1:0] vec_src_code = ch_a_pend ? (rx_irq_a ? 2'b10 : 2'b00) :
                                          (rx_irq_b ? 2'b10 : 2'b00);
    wire       vec_is_cha   = ch_a_pend;
    wire [7:0] mod_vec      = status_aff ? {wr_b[2][7:4], vec_is_cha, vec_src_code, wr_b[2][0]} : wr_b[2];

    assign irq_req = !any_in_svc && (ch_a_pend || ch_b_pend);
    assign irq_vec = (ch_a_pend || ch_b_pend) ? mod_vec : wr_b[2];

    // Combinational read mux
    always @(*) begin
        if (!is_ctrl) begin
            if (!is_chb)
                io_rdata = (rxa_cnt != 7'd0) ? rxf_a[rxa_rd] : 8'h00;
            else
                io_rdata = (rxb_cnt != 7'd0) ? rxf_b[rxb_rd] : 8'h00;
        end else begin
            if (!is_chb) begin
                case (ptr_a)
                    3'd0: io_rdata = {2'b00, 1'b1, 1'b0, 1'b1, 1'b1, (ch_a_pend || ch_b_pend), (rxa_cnt != 7'd0)};
                    3'd1: io_rdata = 8'h01; // All Sent
                    default: io_rdata = 8'h00;
                endcase
            end else begin
                case (ptr_b)
                    3'd0: io_rdata = {2'b00, 1'b1, 1'b0, 1'b1, 1'b1, 1'b0, (rxb_cnt != 7'd0)};
                    3'd1: io_rdata = 8'h01; // All Sent
                    3'd2: io_rdata = irq_req ? mod_vec : wr_b[2];
                    default: io_rdata = 8'h00;
                endcase
            end
        end
    end

    wire cpu_rxa_pop = io_rd && !is_ctrl && !is_chb && (rxa_cnt != 7'd0);
    wire cpu_rxb_pop = io_rd && !is_ctrl &&  is_chb && (rxb_cnt != 7'd0);
    wire cpu_txb_push = io_wr && !is_ctrl && is_chb && (txb_cnt < 7'd64);

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 8; i = i + 1) begin
                wr_a[i] <= 8'h00;
                wr_b[i] <= 8'h00;
            end
            ptr_a    <= 3'd0; ptr_b    <= 3'd0;
            rx_irq_a <= 1'b0; tx_irq_a <= 1'b0; in_svc_a <= 1'b0;
            rx_irq_b <= 1'b0; tx_irq_b <= 1'b0; in_svc_b <= 1'b0;
            rxa_rd   <= 6'd0; rxa_wr   <= 6'd0; rxa_cnt  <= 7'd0;
            rxb_rd   <= 6'd0; rxb_wr   <= 6'd0; rxb_cnt  <= 7'd0;
            txb_rd   <= 6'd0; txb_wr   <= 6'd0; txb_cnt  <= 7'd0;
        end else if (soft_rst) begin
            for (i = 0; i < 8; i = i + 1) begin
                wr_a[i] <= 8'h00;
                wr_b[i] <= 8'h00;
            end
            ptr_a    <= 3'd0; ptr_b    <= 3'd0;
            rx_irq_a <= 1'b0; tx_irq_a <= 1'b0; in_svc_a <= 1'b0;
            rx_irq_b <= 1'b0; tx_irq_b <= 1'b0; in_svc_b <= 1'b0;
            rxa_rd   <= 6'd0; rxa_wr   <= 6'd0; rxa_cnt  <= 7'd0;
            rxb_rd   <= 6'd0; rxb_wr   <= 6'd0; rxb_cnt  <= 7'd0;
            txb_rd   <= 6'd0; txb_wr   <= 6'd0; txb_cnt  <= 7'd0;
        end else begin
            // IRQ acknowledge from cascade controller
            if (irq_ack) begin
                if (ch_a_pend) begin
                    if (rx_irq_a) rx_irq_a <= 1'b0;
                    else          tx_irq_a <= 1'b0;
                    in_svc_a <= 1'b1;
                end else if (ch_b_pend) begin
                    if (rx_irq_b) rx_irq_b <= 1'b0;
                    else          tx_irq_b <= 1'b0;
                    in_svc_b <= 1'b1;
                end
            end

            // Channel A RX FIFO push/pop
            case ({(cha_rx_push && !cha_rx_full), cpu_rxa_pop})
                2'b10: begin
                    rxf_a[rxa_wr] <= cha_rx_data;
                    rxa_wr        <= rxa_wr + 6'd1;
                    rxa_cnt       <= rxa_cnt + 7'd1;
                    if (cha_rx_fire_irq && (wr_a[1][4:3] != 2'b00))
                        rx_irq_a <= 1'b1;
                end
                2'b01: begin
                    rxa_rd  <= rxa_rd + 6'd1;
                    rxa_cnt <= rxa_cnt - 7'd1;
                    if (rxa_cnt == 7'd1)
                        rx_irq_a <= 1'b0;
                end
                2'b11: begin
                    rxf_a[rxa_wr] <= cha_rx_data;
                    rxa_wr        <= rxa_wr + 6'd1;
                    rxa_rd        <= rxa_rd + 6'd1;
                    if (cha_rx_fire_irq && (wr_a[1][4:3] != 2'b00))
                        rx_irq_a <= 1'b1;
                end
                default: ;
            endcase

            // Channel B RX FIFO push/pop
            case ({(chb_rx_push && !chb_rx_full), cpu_rxb_pop})
                2'b10: begin
                    rxf_b[rxb_wr] <= chb_rx_data;
                    rxb_wr        <= rxb_wr + 6'd1;
                    rxb_cnt       <= rxb_cnt + 7'd1;
                    if (wr_b[1][4:3] != 2'b00)
                        rx_irq_b <= 1'b1;
                end
                2'b01: begin
                    rxb_rd  <= rxb_rd + 6'd1;
                    rxb_cnt <= rxb_cnt - 7'd1;
                    if (rxb_cnt == 7'd1)
                        rx_irq_b <= 1'b0;
                end
                2'b11: begin
                    rxf_b[rxb_wr] <= chb_rx_data;
                    rxb_wr        <= rxb_wr + 6'd1;
                    rxb_rd        <= rxb_rd + 6'd1;
                    if (wr_b[1][4:3] != 2'b00)
                        rx_irq_b <= 1'b1;
                end
                default: ;
            endcase

            // Channel B TX FIFO push/pop
            case ({cpu_txb_push, (chb_tx_pop && !chb_tx_empty)})
                2'b10: begin
                    txf_b[txb_wr] <= io_wdata;
                    txb_wr        <= txb_wr + 6'd1;
                    txb_cnt       <= txb_cnt + 7'd1;
                end
                2'b01: begin
                    txb_rd  <= txb_rd + 6'd1;
                    txb_cnt <= txb_cnt - 7'd1;
                end
                2'b11: begin
                    txf_b[txb_wr] <= io_wdata;
                    txb_wr        <= txb_wr + 6'd1;
                    txb_rd        <= txb_rd + 6'd1;
                end
                default: ;
            endcase

            // Control read clears pointer back to 0
            if (io_rd && is_ctrl) begin
                if (!is_chb) ptr_a <= 3'd0;
                else         ptr_b <= 3'd0;
            end

            // CPU Data write triggers TX empty IRQ if enabled
            if (io_wr && !is_ctrl) begin
                if (!is_chb && wr_a[1][1]) tx_irq_a <= 1'b1;
                if ( is_chb && wr_b[1][1]) tx_irq_b <= 1'b1;
            end

            // CPU Control write
            if (io_wr && is_ctrl) begin
                if (!is_chb) begin
                    if (ptr_a == 3'd0) begin
                        wr_a[0] <= io_wdata;
                        ptr_a   <= io_wdata[2:0];
                        case (io_wdata[5:3])
                            3'd3: begin // Channel Reset
                                for (i = 0; i < 8; i = i + 1) wr_a[i] <= 8'h00;
                                ptr_a <= 3'd0; rx_irq_a <= 1'b0; tx_irq_a <= 1'b0; in_svc_a <= 1'b0;
                                rxa_rd <= 6'd0; rxa_wr <= 6'd0; rxa_cnt <= 7'd0;
                            end
                            3'd5: tx_irq_a <= 1'b0; // Reset TX Int Pending
                            3'd7: begin // Return from Interrupt (RETI)
                                in_svc_a <= 1'b0;
                                in_svc_b <= 1'b0;
                                if (rxa_cnt != 7'd0 && wr_a[1][4:3] != 2'b00) rx_irq_a <= 1'b1;
                                if (rxb_cnt != 7'd0 && wr_b[1][4:3] != 2'b00) rx_irq_b <= 1'b1;
                            end
                            default: ;
                        endcase
                    end else begin
                        wr_a[ptr_a] <= io_wdata;
                        if (ptr_a == 3'd1 && io_wdata[4:3] != 2'b00 && rxa_cnt != 7'd0)
                            rx_irq_a <= 1'b1;
                        ptr_a       <= 3'd0;
                    end
                end else begin
                    if (ptr_b == 3'd0) begin
                        wr_b[0] <= io_wdata;
                        ptr_b   <= io_wdata[2:0];
                        case (io_wdata[5:3])
                            3'd3: begin // Channel Reset (preserve shared WR2 and WR1[2] SAV per Z80-SIO silicon)
                                wr_b[0] <= 8'h00;
                                wr_b[1] <= {5'b00000, wr_b[1][2], 2'b00};
                                wr_b[3] <= 8'h00;
                                wr_b[4] <= 8'h00;
                                wr_b[5] <= 8'h00;
                                wr_b[6] <= 8'h00;
                                wr_b[7] <= 8'h00;
                                ptr_b <= 3'd0; rx_irq_b <= 1'b0; tx_irq_b <= 1'b0; in_svc_b <= 1'b0;
                                rxb_rd <= 6'd0; rxb_wr <= 6'd0; rxb_cnt <= 7'd0;
                            end
                            3'd5: tx_irq_b <= 1'b0;
                            3'd7: begin
                                in_svc_a <= 1'b0;
                                in_svc_b <= 1'b0;
                                if (rxa_cnt != 7'd0 && wr_a[1][4:3] != 2'b00) rx_irq_a <= 1'b1;
                                if (rxb_cnt != 7'd0 && wr_b[1][4:3] != 2'b00) rx_irq_b <= 1'b1;
                            end
                            default: ;
                        endcase
                    end else begin
                        wr_b[ptr_b] <= io_wdata;
                        if (ptr_b == 3'd1 && io_wdata[4:3] != 2'b00 && rxb_cnt != 7'd0)
                            rx_irq_b <= 1'b1;
                        ptr_b       <= 3'd0;
                    end
                end
            end
        end
    end
endmodule
