`timescale 1ns / 1ps

module nvp_controller #(
    parameter [7:0] V_MIN      = 8'd75,  // Hard brownout cutoff (~1.8V scaled)
    parameter [7:0] V_WARN_BASE= 8'd85,  // Base warning threshold (0 dirty regs)
    parameter [7:0] V_THROTTLE = 8'd110, // Dynamic pipeline throttle threshold
    parameter [7:0] V_ON       = 8'd140  // Turn-on hysteresis threshold (~2.7V scaled)
)(
    input  wire        clk,
    input  wire        cold_rst,         // True manufacturing cold reset
    input  wire        por_rst,          // Power-on reset pulse when v_cap recovers from < V_MIN

    // Capacitor Voltage Sensor Input
    input  wire [7:0]  v_cap,

    // Pipeline Status & Control
    input  wire        pipe_empty,       // High when ID, EX, and MEM hold no valid instructions
    input  wire [31:0] arch_pc,          // Current architectural PC from core
    output reg         pipe_freeze,      // Freezes entire core during BACKUP/SLEEP/RESTORE
    output reg         drain_hold,       // Stops IF fetch and drains in-flight pipeline
    output wire        energy_throttle,  // Throttles speculative fetches when v_cap < V_THROTTLE
    output reg         pc_restore_en,    // Loads restored PC into core
    output reg  [31:0] pc_restore_val,

    // Dirty Register Interface
    input  wire        any_dirty,
    input  wire [4:0]  first_dirty_idx,
    input  wire [5:0]  dirty_count,
    input  wire [31:0] nvp_rd_data,
    output reg         nvp_clear_dirty_bit,
    output reg         nvp_clear_all_dirty,
    output wire [4:0]  nvp_rd_addr,
    output reg         nvp_restore_we,
    output reg  [4:0]  nvp_restore_addr,
    output reg  [31:0] nvp_restore_data,

    // Non-Volatile State FRAM Interface (Ping-Pong Double Buffered)
    output reg         nv_state_we,
    output reg         nv_slot_sel,      // 0: Slot A, 1: Slot B
    output reg  [5:0]  nv_state_addr,    // 0: PC, 1..31: x1..x31
    output reg  [31:0] nv_state_wdata,
    input  wire [31:0] nv_state_rdata,

    // Non-Volatile Metadata & WAR Undo Rollback Handshake
    input  wire        nv_ckpt_valid,    // Persistent flag in FRAM
    input  wire        nv_active_slot,   // Persistent active slot pointer in FRAM
    output reg         nv_commit_we,     // Atomically commits new active_slot & ckpt_valid=1
    output reg         nv_commit_slot,
    output reg         undo_rollback_start,
    input  wire        undo_rollback_done,
    output reg         undo_clear_log,
    input  wire        undo_full_req,

    // Telemetry / Paper Benchmarking Counters
    output reg  [31:0] stat_ckpt_count,
    output reg  [31:0] stat_backup_cycles,
    output reg  [31:0] stat_brownout_count
);

    // FSM State Encodings
    localparam S_BOOT_CHECK  = 3'd0;
    localparam S_RESTORE_UND = 3'd1;
    localparam S_RESTORE_REG = 3'd2;
    localparam S_RUN         = 3'd3;
    localparam S_DRAIN_PIPE  = 3'd4;
    localparam S_BACKUP_DIFF = 3'd5;
    localparam S_BACKUP_PC   = 3'd6;
    localparam S_SLEEP       = 3'd7;

    reg [2:0] state, next_state;
    reg [5:0] restore_idx;

    // Dynamic Dirty-Aware V_WARN Threshold:
    // Scales upward by 0.5 LSB per dirty register so large checkpoints trigger earlier
    wire [8:0] v_warn_calc = {1'b0, V_WARN_BASE} + {4'd0, dirty_count[5:1]};
    wire [7:0] v_warn_dyn  = (v_warn_calc > 9'd255) ? 8'd255 : v_warn_calc[7:0];

    assign energy_throttle = (state == S_RUN) && (v_cap <= V_THROTTLE);
    assign nvp_rd_addr     = first_dirty_idx;

    // Synchronous State & Counters
    always @(posedge clk or posedge cold_rst) begin
        if (cold_rst) begin
            state               <= S_SLEEP;
            restore_idx         <= 6'd0;
            stat_ckpt_count     <= 32'd0;
            stat_backup_cycles  <= 32'd0;
            stat_brownout_count <= 32'd0;
        end else if (por_rst || (v_cap <= V_MIN && state != S_SLEEP)) begin
            // Hard brownout collapse overrides any active state
            state               <= S_SLEEP;
            restore_idx         <= 6'd0;
            if (state != S_SLEEP)
                stat_brownout_count <= stat_brownout_count + 32'd1;
        end else begin
            state <= next_state;

            if (state == S_RESTORE_REG)
                restore_idx <= restore_idx + 6'd1;
            else
                restore_idx <= 6'd0;

            if (state == S_DRAIN_PIPE || state == S_BACKUP_DIFF || state == S_BACKUP_PC)
                stat_backup_cycles <= stat_backup_cycles + 32'd1;

            if (state == S_BACKUP_PC)
                stat_ckpt_count <= stat_ckpt_count + 32'd1;
        end
    end

    // Next-State Logic
    always @(*) begin
        next_state = state;
        case (state)
            S_SLEEP: begin
                if (v_cap >= V_ON)
                    next_state = S_BOOT_CHECK;
            end

            S_BOOT_CHECK: begin
                next_state = S_RESTORE_UND; // Always roll back any uncheckpointed FRAM writes!
            end

            S_RESTORE_UND: begin
                if (undo_rollback_done)
                    next_state = nv_ckpt_valid ? S_RESTORE_REG : S_RUN;
            end

            S_RESTORE_REG: begin
                if (restore_idx == 6'd31)
                    next_state = S_RUN;
            end

            S_RUN: begin
                if ((v_cap <= v_warn_dyn) || undo_full_req)
                    next_state = S_DRAIN_PIPE;
            end

            S_DRAIN_PIPE: begin
                if (pipe_empty)
                    next_state = any_dirty ? S_BACKUP_DIFF : S_BACKUP_PC;
            end

            S_BACKUP_DIFF: begin
                // Stay in BACKUP_DIFF until priority encoder clears the last dirty bit
                if (!any_dirty)
                    next_state = S_BACKUP_PC;
            end

            S_BACKUP_PC: begin
                next_state = S_SLEEP;
            end

            default: next_state = S_SLEEP;
        endcase
    end

    // Output & Datapath Control Logic
    always @(*) begin
        pipe_freeze         = 1'b1;
        drain_hold          = 1'b0;
        pc_restore_en       = 1'b0;
        pc_restore_val      = 32'b0;
        nvp_clear_dirty_bit = 1'b0;
        nvp_clear_all_dirty = 1'b0;
        nvp_restore_we      = 1'b0;
        nvp_restore_addr    = 5'd0;
        nvp_restore_data    = 32'b0;
        nv_state_we         = 1'b0;
        nv_slot_sel         = ~nv_active_slot; // Write to INACTIVE ping-pong slot
        nv_state_addr       = 6'd0;
        nv_state_wdata      = 32'b0;
        nv_commit_we        = 1'b0;
        nv_commit_slot      = ~nv_active_slot;
        undo_rollback_start = 1'b0;
        undo_clear_log      = 1'b0;

        case (state)
            S_BOOT_CHECK: begin
                pipe_freeze         = 1'b1;
                nvp_clear_all_dirty = 1'b1;
                if (!nv_ckpt_valid) begin
                    pc_restore_en  = 1'b1;
                    pc_restore_val = 32'h0000_0000;
                end
            end

            S_RESTORE_UND: begin
                pipe_freeze         = 1'b1;
                undo_rollback_start = 1'b1;
            end

            S_RESTORE_REG: begin
                pipe_freeze   = 1'b1;
                nv_slot_sel   = nv_active_slot; // Read from ACTIVE committed slot
                nv_state_addr = restore_idx;
                if (restore_idx == 6'd0) begin
                    pc_restore_en  = 1'b1;
                    pc_restore_val = nv_state_rdata;
                end else begin
                    nvp_restore_we   = 1'b1;
                    nvp_restore_addr = restore_idx[4:0];
                    nvp_restore_data = nv_state_rdata;
                end
            end

            S_RUN: begin
                pipe_freeze = 1'b0;
            end

            S_DRAIN_PIPE: begin
                pipe_freeze = 1'b0;
                drain_hold  = 1'b1;
            end

            S_BACKUP_DIFF: begin
                pipe_freeze = 1'b1;
                if (any_dirty) begin
                    nv_state_we         = 1'b1;
                    nv_slot_sel         = ~nv_active_slot;
                    nv_state_addr       = {1'b0, first_dirty_idx};
                    nv_state_wdata      = nvp_rd_data;
                    nvp_clear_dirty_bit = 1'b1;
                end
            end

            S_BACKUP_PC: begin
                pipe_freeze    = 1'b1;
                nv_state_we    = 1'b1;
                nv_slot_sel    = ~nv_active_slot;
                nv_state_addr  = 6'd0; // Address 0 in slot stores architectural PC
                nv_state_wdata = arch_pc;
                nv_commit_we   = 1'b1; // Atomically flip active_slot & mark valid
                nv_commit_slot = ~nv_active_slot;
                undo_clear_log = 1'b1; // Discard logged WAR entries; state is now clean
            end

            S_SLEEP: begin
                pipe_freeze = 1'b1;
            end
        endcase
    end

endmodule