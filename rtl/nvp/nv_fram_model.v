`timescale 1ns / 1ps

module nv_fram_model (
    input  wire        clk,
    input  wire        cold_rst,        // Cleared ONLY on initial manufacturing reset

    // Authoritative Non-Volatile State FRAM Interface
    input  wire        nv_state_we,
    input  wire        nv_slot_sel,     // Retained for top-level compatibility
    input  wire [5:0]  nv_state_addr,   // 0: PC, 1..31: GPRs
    input  wire [31:0] nv_state_wdata,
    output wire [31:0] nv_state_rdata,

    // Persistent Commit Metadata
    output reg         nv_ckpt_valid,
    output reg         nv_active_slot,
    input  wire        nv_commit_we,
    input  wire        nv_commit_slot,

    // Core Data FRAM Interface (MEM Stage)
    input  wire        mem_read,
    input  wire        mem_write,
    input  wire        mem_busy,        // Blocks write on cycle 1 of WAR undo capture
    input  wire [2:0]  funct3,
    input  wire [31:0] addr,
    input  wire [31:0] write_data,
    output reg  [31:0] read_data,
    output wire [31:0] raw_word_rdata,  // Unmasked 32-bit word for WAR Undo Buffer

    // WAR Undo Rollback Port
    input  wire        rb_fram_we,
    input  wire [7:0]  rb_fram_word_addr,
    input  wire [31:0] rb_fram_wdata
);

    // 1. Authoritative Non-Volatile State FRAM (32 words: 0=PC, 1..31=x1..x31)
    reg [31:0] state_fram [0:31];

    // 2. 1 KB Data FRAM (256 x 32-bit words)
    reg [31:0] data_fram [0:255];

    integer i;

    // Asynchronous State FRAM Read
    assign nv_state_rdata = state_fram[nv_state_addr[4:0]];

    // Asynchronous Raw Word Read for WAR Undo Capture
    wire [7:0] word_idx = addr[9:2];
    wire [1:0] byte_off = addr[1:0];
    assign raw_word_rdata = data_fram[word_idx];

    // Synchronous Non-Volatile Writes (Preserved across brownouts / por_rst)
    always @(posedge clk or posedge cold_rst) begin
        if (cold_rst) begin
            nv_ckpt_valid  <= 1'b0;
            nv_active_slot <= 1'b0;
            for (i = 0; i < 32; i = i + 1)
                state_fram[i] <= 32'b0;
            for (i = 0; i < 256; i = i + 1)
                data_fram[i] <= 32'b0;
        end else begin
            // A. Differential State FRAM Write (preserves unmodified registers)
            if (nv_state_we)
                state_fram[nv_state_addr[4:0]] <= nv_state_wdata;

            // B. Atomic Checkpoint Commit Pointer
            if (nv_commit_we) begin
                nv_ckpt_valid  <= 1'b1;
                nv_active_slot <= nv_commit_slot;
            end

            // C. Data FRAM Write (Rollback takes priority during RESTORE)
            if (rb_fram_we) begin
                data_fram[rb_fram_word_addr] <= rb_fram_wdata;
            end else if (mem_write && !mem_busy) begin
                case (funct3)
                    3'b000: begin // SB
                        case (byte_off)
                            2'b00: data_fram[word_idx][7:0]   <= write_data[7:0];
                            2'b01: data_fram[word_idx][15:8]  <= write_data[7:0];
                            2'b10: data_fram[word_idx][23:16] <= write_data[7:0];
                            2'b11: data_fram[word_idx][31:24] <= write_data[7:0];
                        endcase
                    end
                    3'b001: begin // SH
                        if (byte_off[1] == 1'b0)
                            data_fram[word_idx][15:0]  <= write_data[15:0];
                        else
                            data_fram[word_idx][31:16] <= write_data[15:0];
                    end
                    3'b010: data_fram[word_idx] <= write_data; // SW
                    default: ;
                endcase
            end
        end
    end

    // Asynchronous Data FRAM Read with Sign/Zero Extension (LB, LH, LW, LBU, LHU)
    reg [7:0]  selected_byte;
    reg [15:0] selected_half;

    always @(*) begin
        case (byte_off)
            2'b00: selected_byte = raw_word_rdata[7:0];
            2'b01: selected_byte = raw_word_rdata[15:8];
            2'b10: selected_byte = raw_word_rdata[23:16];
            2'b11: selected_byte = raw_word_rdata[31:24];
        endcase

        selected_half = byte_off[1] ? raw_word_rdata[31:16] : raw_word_rdata[15:0];

        if (!mem_read) begin
            read_data = 32'b0;
        end else begin
            case (funct3)
                3'b000:  read_data = {{24{selected_byte[7]}}, selected_byte};
                3'b001:  read_data = {{16{selected_half[15]}}, selected_half};
                3'b010:  read_data = raw_word_rdata;
                3'b100:  read_data = {24'b0, selected_byte};
                3'b101:  read_data = {16'b0, selected_half};
                default: read_data = raw_word_rdata;
            endcase
        end
    end

endmodule