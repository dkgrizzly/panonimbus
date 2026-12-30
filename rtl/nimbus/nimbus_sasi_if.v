// SPDX-License-Identifier: GPL-3.0-or-later
// PanoNimbus — SASI / SCSI Hard Disk Host Adapter ($0410-$041F)
// Implements SASI bus phases (BUS_FREE/COMMAND/DATA_IN/DATA_OUT/STATUS/MESSAGE),
// 6/10-byte CDB capture, 512 B block buffer BRAM, hardware DRQ1, and Hazard3 doorbell.

`timescale 1ns / 1ps

module nimbus_sasi_if (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,

    // Nimbus CPU / DMA1 I/O interface ($0410-$0417 Ctrl/Stat, $0418-$041F Data)
    input  wire        io_rd,
    input  wire        io_wr,
    input  wire        io_is_data,      // cpu_addr[3]: 0=Ctrl/Stat, 1=Data
    input  wire [7:0]  io_wdata,
    output reg  [7:0]  io_rdata,

    // Floppy status mirror bits (lower 3 bits of $0410 read per RM Nimbus hardware)
    input  wire        fdc_motor_on,
    input  wire        fdc_cur_present,
    input  wire        sasi_dma_en,     // reg400[6]

    output wire        sasi_irq,
    output wire        sasi_drq,

    // Hazard3 Host SCSI Target Doorbell & 512 B Data Buffer Port
    output reg         host_cdb_req,    // High when CDB captured and awaiting Hazard3 exec
    output reg         host_data_req,   // High when DATA_OUT buffer filled or next DATA_IN needed
    output wire [79:0] host_cdb_flat,   // 10-byte CDB (cdb[0] in [7:0] .. cdb[9] in [79:72])
    input  wire        host_resp_wr,    // 1-cycle pulse from Hazard3 setting next phase
    input  wire [2:0]  host_resp_phase, // 2=DATA_IN, 3=DATA_OUT, 4=STATUS
    input  wire [9:0]  host_resp_len,   // Bytes available in 512 B buffer (1..512)
    input  wire [7:0]  host_resp_status,// SCSI status byte (0x00=GOOD, 0x02=CHECK)
    input  wire        host_resp_more,  // 1=more 512B chunks follow in multi-block transfer

    input  wire        buf_host_wr,
    input  wire [8:0]  buf_host_addr,
    input  wire [7:0]  buf_host_wdata,
    output wire [7:0]  buf_host_rdata
);

    localparam [2:0]
        PH_BUS_FREE = 3'd0,
        PH_COMMAND  = 3'd1,
        PH_DATA_IN  = 3'd2,
        PH_DATA_OUT = 3'd3,
        PH_STATUS   = 3'd4,
        PH_MESSAGE  = 3'd5,
        PH_HOST_WAIT= 3'd6;

    reg [7:0] data_buf [0:511];
    assign buf_host_rdata = data_buf[buf_host_addr];
    wire sasi_cpu_buf_wr = io_wr && io_is_data && (phase == PH_DATA_OUT);
    always @(posedge clk) begin
        if (buf_host_wr)
            data_buf[buf_host_addr] <= buf_host_wdata;
        else if (sasi_cpu_buf_wr)
            data_buf[buf_pos[8:0]] <= io_wdata;
    end

    reg [2:0] phase;
    reg [7:0] ctrl_reg;
    reg [7:0] sel_id;
    reg [7:0] status_byte;
    reg [7:0] cdb [0:9];
    reg [3:0] cdb_len;
    reg [3:0] cdb_idx;
    reg [9:0] buf_len;
    reg [9:0] buf_pos;
    reg       more_chunks;
    reg       wait_is_out;

    assign host_cdb_flat = {cdb[9], cdb[8], cdb[7], cdb[6], cdb[5], cdb[4], cdb[3], cdb[2], cdb[1], cdb[0]};
    assign sasi_irq      = ctrl_reg[2] && (phase == PH_STATUS || phase == PH_MESSAGE);
    assign sasi_drq      = sasi_dma_en && ((phase == PH_DATA_IN || phase == PH_DATA_OUT) && (buf_pos < buf_len));

    reg [7:0] phase_bits;
    always @(*) begin
        case (phase)
            PH_COMMAND:  phase_bits = 8'hD8; // REQ | C/D | BSY | !MSG
            PH_DATA_IN:  phase_bits = 8'hB8; // REQ | I/O | BSY | !MSG
            PH_DATA_OUT: phase_bits = 8'h98; // REQ | BSY | !MSG
            PH_STATUS:   phase_bits = 8'hF8; // REQ | C/D | I/O | BSY | !MSG
            PH_MESSAGE:  phase_bits = 8'hF0; // REQ | C/D | I/O | BSY | MSG=0
            PH_HOST_WAIT:phase_bits = 8'h18; // BSY | !MSG (REQ=0 while host serves block)
            default:     phase_bits = 8'h08; // BUS_FREE state. Keep MSG inactive (!MSG = 1).
        endcase
    end

    wire [7:0] stat_read = phase_bits | {5'd0, fdc_motor_on, 1'b1, fdc_cur_present};

    always @(*) begin
        if (!io_is_data) begin
            io_rdata = stat_read;
        end else begin
            case (phase)
                PH_BUS_FREE: io_rdata = sel_id;
                PH_DATA_IN:  io_rdata = (buf_pos < buf_len) ? data_buf[buf_pos[8:0]] : 8'h00;
                PH_STATUS:   io_rdata = status_byte;
                PH_MESSAGE:  io_rdata = 8'h00;
                default:     io_rdata = 8'hFF;
            endcase
        end
    end

    integer ci;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase         <= PH_BUS_FREE;
            ctrl_reg      <= 8'h00;
            sel_id        <= 8'h00;
            status_byte   <= 8'h00;
            for (ci = 0; ci < 10; ci = ci + 1) cdb[ci] <= 8'h00;
            cdb_len       <= 4'd6;
            cdb_idx       <= 4'd0;
            buf_len       <= 10'd0;
            buf_pos       <= 10'd0;
            more_chunks   <= 1'b0;
            wait_is_out   <= 1'b0;
            host_cdb_req  <= 1'b0;
            host_data_req <= 1'b0;
        end else if (soft_rst) begin
            phase         <= PH_BUS_FREE;
            ctrl_reg      <= 8'h00;
            sel_id        <= 8'h00;
            status_byte   <= 8'h00;
            cdb_len       <= 4'd6;
            cdb_idx       <= 4'd0;
            buf_len       <= 10'd0;
            buf_pos       <= 10'd0;
            more_chunks   <= 1'b0;
            wait_is_out   <= 1'b0;
            host_cdb_req  <= 1'b0;
            host_data_req <= 1'b0;
        end else begin
            // Hazard3 host response
            if (host_resp_wr) begin
                host_cdb_req  <= 1'b0;
                host_data_req <= 1'b0;
                status_byte   <= host_resp_status;
                buf_len       <= host_resp_len;
                buf_pos       <= 10'd0;
                more_chunks   <= host_resp_more;
                phase         <= host_resp_phase;
            end

            // CPU / DMA1 reads on Data port
            if (io_rd && io_is_data) begin
                case (phase)
                    PH_DATA_IN: begin
                        if (buf_pos + 10'd1 >= buf_len) begin
                            if (more_chunks) begin
                                host_data_req <= 1'b1;
                                wait_is_out   <= 1'b0;
                                phase         <= PH_HOST_WAIT;
                            end else begin
                                phase <= PH_STATUS;
                            end
                        end else begin
                            buf_pos <= buf_pos + 10'd1;
                        end
                    end
                    PH_STATUS:  phase <= PH_MESSAGE;
                    PH_MESSAGE: phase <= PH_BUS_FREE;
                    default: ;
                endcase
            end

            // CPU / DMA1 writes
            if (io_wr) begin
                if (!io_is_data) begin
                    ctrl_reg <= io_wdata;
                    if (io_wdata[0]) begin // RST
                        phase         <= PH_BUS_FREE;
                        sel_id        <= 8'h00;
                        cdb_idx       <= 4'd0;
                        buf_len       <= 10'd0;
                        buf_pos       <= 10'd0;
                        host_cdb_req  <= 1'b0;
                        host_data_req <= 1'b0;
                    end else if (io_wdata[1] && phase == PH_BUS_FREE && sel_id[0]) begin // Select target ID 0 only.
                        phase   <= PH_COMMAND;
                        cdb_idx <= 4'd0;
                        cdb_len <= 4'd6;
                    end
                end else begin
                    if (phase == PH_BUS_FREE) begin
                        sel_id <= io_wdata;
                    end else if (phase == PH_COMMAND) begin
                        cdb[cdb_idx] <= io_wdata;
                        if (cdb_idx == 4'd0 && io_wdata[7:5] == 3'b001)
                            cdb_len <= 4'd10;
                        if (cdb_idx + 4'd1 >= ((cdb_idx == 4'd0 && io_wdata[7:5] == 3'b001) ? 4'd10 : cdb_len)) begin
                            host_cdb_req <= 1'b1;
                            phase        <= PH_HOST_WAIT;
                        end else begin
                            cdb_idx <= cdb_idx + 4'd1;
                        end
                    end else if (phase == PH_DATA_OUT) begin
                        if (buf_pos + 10'd1 >= buf_len) begin
                            host_data_req <= 1'b1;
                            wait_is_out   <= 1'b1;
                            phase         <= PH_HOST_WAIT;
                        end else begin
                            buf_pos <= buf_pos + 10'd1;
                        end
                    end
                end
            end
        end
    end
endmodule
