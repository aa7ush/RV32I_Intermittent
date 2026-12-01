`timescale 1ns / 1ps

module regfile_dirty (
    input  wire        clk,
    input  wire        cold_rst,        // True cold reset (clears dirty vector & regs)
    input  wire        brownout_rst,

    // Standard RV32I Pipeline Ports (ID read, WB write)
    input  wire        we,
    input  wire [4:0]  rs1,
    input  wire [4:0]  rs2,
    input  wire [4:0]  rd,
    input  wire [31:0] wd,
    output wire [31:0] rd1,
    output wire [31:0] rd2,

    // NVP Checkpointing & Restore Ports
    input  wire        nvp_clear_dirty_bit, // Clears dirty[nvp_dirty_idx] after backup
    input  wire        nvp_clear_all_dirty, // Clears all dirty bits after restore/cold boot
    input  wire [4:0]  nvp_rd_addr,         // Address read by NVP serializer
    output wire [31:0] nvp_rd_data,         // Register data out to FRAM

    input  wire        nvp_restore_we,      // Restore write enable from FRAM
    input  wire [4:0]  nvp_restore_addr,    // Restore register index (1..31)
    input  wire [31:0] nvp_restore_data,    // Restore register value

    // Dirty Status Outputs to NVP Controller
    output wire [31:1] dirty_vec,
    output wire        any_dirty,
    output reg  [4:0]  first_dirty_idx,
    output wire [5:0]  dirty_count
);

    wire core_rst = cold_rst | brownout_rst;

    reg [31:0] regs [31:0];
    reg [31:1] dirty;
    integer i;

    assign dirty_vec = dirty;
    assign any_dirty = |dirty;

    // Combinational Priority Encoder: finds lowest set bit in dirty[31:1]
    always @(*) begin
        first_dirty_idx = 5'd0;
        for (i = 31; i >= 1; i = i - 1) begin
            if (dirty[i])
                first_dirty_idx = i[4:0];
        end
    end

    // Combinational Popcount of dirty[31:1] for Dynamic V_WARN scaling
    reg [5:0] pop_cnt;
    always @(*) begin
        pop_cnt = 6'd0;
        for (i = 1; i <= 31; i = i + 1) begin
            pop_cnt = pop_cnt + {5'd0, dirty[i]};
        end
    end
    assign dirty_count = pop_cnt;

    // Same-cycle WB->ID bypass + hardwired x0
    assign rd1 = (rs1 == 5'd0)       ? 32'b0 :
                 (we && (rd == rs1)) ? wd    :
                                       regs[rs1];

    assign rd2 = (rs2 == 5'd0)       ? 32'b0 :
                 (we && (rd == rs2)) ? wd    :
                                       regs[rs2];

    // Asynchronous read for NVP serialization
    assign nvp_rd_data = (nvp_rd_addr == 5'd0) ? 32'b0 : regs[nvp_rd_addr];

    // Synchronous Register File & Dirty Bit Vector Update
    always @(posedge clk or posedge core_rst) begin
        if (core_rst) begin
            for (i = 0; i < 32; i = i + 1)
                regs[i] <= 32'b0;
            dirty <= 31'b0;
        end else begin
            // 1. Register File Write (NVP Restore takes priority over normal WB)
            if (nvp_restore_we && (nvp_restore_addr != 5'd0)) begin
                regs[nvp_restore_addr] <= nvp_restore_data;
            end else if (we && (rd != 5'd0)) begin
                regs[rd] <= wd;
            end

            // 2. Dirty Vector Management
            if (nvp_clear_all_dirty) begin
                dirty <= 31'b0;
            end else begin
                if (nvp_clear_dirty_bit && (nvp_rd_addr != 5'd0))
                    dirty[nvp_rd_addr] <= 1'b0;
                if (we && (rd != 5'd0))
                    dirty[rd] <= 1'b1;
            end
        end
    end

endmodule