`timescale 1ns / 1ps

module war_undo_buffer #(
    parameter LOG_DEPTH = 16,
    parameter PTR_WIDTH = 4
)(
    input  wire        clk,
    input  wire        cold_rst,

    // Core MEM-Stage Interface
    input  wire        dmem_write,
    input  wire [31:0] dmem_addr,
    output wire        dmem_busy,

    // Raw Word Read from Data FRAM (before overwrite)
    input  wire [31:0] fram_raw_rdata,

    // NVP Controller Handshake
    input  wire        undo_rollback_start,
    output wire        undo_rollback_done,
    input  wire        undo_clear_log,
    output wire        undo_full_req,

    // Rollback Write Port to Data FRAM
    output reg         rb_fram_we,
    output reg  [7:0]  rb_fram_word_addr,
    output reg  [31:0] rb_fram_wdata,

    // Paper Evaluation Telemetry
    output reg  [31:0] stat_undo_logs_written,
    output reg  [31:0] stat_undo_rollbacks
);

    // Non-Volatile Undo Log Storage (Models dedicated NV-Latch / FRAM Undo Table)
    reg [7:0]  nv_log_addr  [0:LOG_DEPTH-1];
    reg [31:0] nv_log_data  [0:LOG_DEPTH-1];
    reg        nv_log_valid [0:LOG_DEPTH-1];
    reg [PTR_WIDTH:0] nv_log_count; // 0..16

    wire [7:0] word_addr = dmem_addr[9:2];
    integer i;

    // 1. Combinational CAM Tag Lookup
    reg cam_hit;
    always @(*) begin
        cam_hit = 1'b0;
        for (i = 0; i < LOG_DEPTH; i = i + 1) begin
            if (nv_log_valid[i] && (nv_log_addr[i] == word_addr))
                cam_hit = 1'b1;
        end
    end

    // Assert busy for 1 cycle on a first-write CAM miss to capture pre-write FRAM data
    wire need_log_capture = dmem_write && !cam_hit && (nv_log_count < LOG_DEPTH[PTR_WIDTH:0]);
    assign dmem_busy      = need_log_capture;
    assign undo_full_req  = (nv_log_count >= LOG_DEPTH[PTR_WIDTH:0]);

    // 2. Rollback Sequencing State
    reg rollback_active;
    assign undo_rollback_done = undo_rollback_start && !rollback_active && (nv_log_count == 0);

    always @(posedge clk or posedge cold_rst) begin
        if (cold_rst) begin
            nv_log_count           <= 0;
            rollback_active        <= 1'b0;
            rb_fram_we             <= 1'b0;
            rb_fram_word_addr      <= 8'd0;
            rb_fram_wdata          <= 32'd0;
            stat_undo_logs_written <= 32'd0;
            stat_undo_rollbacks    <= 32'd0;
            for (i = 0; i < LOG_DEPTH; i = i + 1) begin
                nv_log_addr[i]  <= 8'd0;
                nv_log_data[i]  <= 32'd0;
                nv_log_valid[i] <= 1'b0;
            end
        end else begin
            rb_fram_we <= 1'b0; // Default pulse low

            // Case A: Clean checkpoint committed -> invalidate undo log in 1 cycle
            if (undo_clear_log) begin
                nv_log_count    <= 0;
                rollback_active <= 1'b0;
                for (i = 0; i < LOG_DEPTH; i = i + 1)
                    nv_log_valid[i] <= 1'b0;
            end

            // Case B: Power restored after brownout -> replay undo log in reverse
            else if (undo_rollback_start) begin
                if (nv_log_count > 0) begin
                    rollback_active     <= 1'b1;
                    rb_fram_we          <= 1'b1;
                    rb_fram_word_addr   <= nv_log_addr[nv_log_count - 1];
                    rb_fram_wdata       <= nv_log_data[nv_log_count - 1];
                    nv_log_valid[nv_log_count - 1] <= 1'b0;
                    nv_log_count        <= nv_log_count - 1;
                    stat_undo_rollbacks <= stat_undo_rollbacks + 32'd1;
                end else begin
                    rollback_active <= 1'b0;
                end
            end

            // Case C: Normal execution -> capture first write to unlogged FRAM word
            else if (need_log_capture) begin
                nv_log_addr[nv_log_count[PTR_WIDTH-1:0]]  <= word_addr;
                nv_log_data[nv_log_count[PTR_WIDTH-1:0]]  <= fram_raw_rdata;
                nv_log_valid[nv_log_count[PTR_WIDTH-1:0]] <= 1'b1;
                nv_log_count                              <= nv_log_count + 1;
                stat_undo_logs_written                    <= stat_undo_logs_written + 32'd1;
            end
        end
    end

endmodule