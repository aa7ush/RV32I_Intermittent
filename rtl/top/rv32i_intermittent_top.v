`timescale 1ns / 1ps

module rv32i_intermittent_top #(
    parameter [7:0] V_MIN       = 8'd75,
    parameter [7:0] V_WARN_BASE = 8'd85,
    parameter [7:0] V_THROTTLE  = 8'd110,
    parameter [7:0] V_ON        = 8'd140
)(
    input  wire        clk,
    input  wire        cold_rst,
    input  wire        por_rst,
    input  wire [7:0]  v_cap,

    // Telemetry & Verification Outputs
    output wire [31:0] arch_pc,
    output wire [31:0] debug_instr,
    output wire [31:0] debug_alu_res,
    output wire [5:0]  dirty_count,
    output wire [31:0] stat_ckpt_count,
    output wire [31:0] stat_backup_cycles,
    output wire [31:0] stat_brownout_count,
    output wire [31:0] stat_undo_logs_written,
    output wire [31:0] stat_undo_rollbacks
);

    // Core <-> NVP Controller Wires
    wire        pipe_freeze, drain_hold, energy_throttle;
    wire        pc_restore_en, pipe_empty;
    wire [31:0] pc_restore_val;

    wire        nvp_clear_dirty_bit, nvp_clear_all_dirty;
    wire [4:0]  nvp_rd_addr, first_dirty_idx, nvp_restore_addr;
    wire [31:0] nvp_rd_data, nvp_restore_data;
    wire        nvp_restore_we, any_dirty;
    wire [31:1] dirty_vec;

    // Core <-> Data FRAM & WAR Undo Buffer Wires
    wire        dmem_read, dmem_write, dmem_busy;
    wire [2:0]  dmem_funct3;
    wire [31:0] dmem_addr, dmem_wdata, dmem_rdata, fram_raw_rdata;

    // NVP Controller <-> FRAM & Undo Buffer Wires
    wire        nv_state_we, nv_slot_sel, nv_ckpt_valid, nv_active_slot;
    wire        nv_commit_we, nv_commit_slot;
    wire [5:0]  nv_state_addr;
    wire [31:0] nv_state_wdata, nv_state_rdata;

    wire        undo_rollback_start, undo_rollback_done, undo_clear_log, undo_full_req;
    wire        rb_fram_we;
    wire [7:0]  rb_fram_word_addr;
    wire [31:0] rb_fram_wdata;

    // 1. 5-Stage Intermittent RV32I Core
    rv32i_core_intermittent u_core (
        .clk(clk), .cold_rst(cold_rst),
        .brownout_rst(por_rst || (v_cap <= V_MIN)),
        .pipe_freeze(pipe_freeze), .drain_hold(drain_hold),
        .energy_throttle(energy_throttle),
        .pc_restore_en(pc_restore_en), .pc_restore_val(pc_restore_val),
        .pipe_empty(pipe_empty), .arch_pc(arch_pc),
        .nvp_clear_dirty_bit(nvp_clear_dirty_bit),
        .nvp_clear_all_dirty(nvp_clear_all_dirty),
        .nvp_rd_addr(nvp_rd_addr), .nvp_rd_data(nvp_rd_data),
        .nvp_restore_we(nvp_restore_we), .nvp_restore_addr(nvp_restore_addr),
        .nvp_restore_data(nvp_restore_data),
        .dirty_vec(dirty_vec), .any_dirty(any_dirty),
        .first_dirty_idx(first_dirty_idx), .dirty_count(dirty_count),
        .dmem_read(dmem_read), .dmem_write(dmem_write),
        .dmem_funct3(dmem_funct3), .dmem_addr(dmem_addr),
        .dmem_wdata(dmem_wdata), .dmem_rdata(dmem_rdata),
        .dmem_busy(dmem_busy),
        .debug_instr(debug_instr), .debug_alu_res(debug_alu_res)
    );

    // 2. Non-Volatile Processor (NVP) FSM & Dynamic Threshold Controller
    nvp_controller #(
        .V_MIN(V_MIN), .V_WARN_BASE(V_WARN_BASE),
        .V_THROTTLE(V_THROTTLE), .V_ON(V_ON)
    ) u_nvp_ctrl (
        .clk(clk), .cold_rst(cold_rst), .por_rst(por_rst),
        .v_cap(v_cap), .pipe_empty(pipe_empty), .arch_pc(arch_pc),
        .pipe_freeze(pipe_freeze), .drain_hold(drain_hold),
        .energy_throttle(energy_throttle),
        .pc_restore_en(pc_restore_en), .pc_restore_val(pc_restore_val),
        .any_dirty(any_dirty), .first_dirty_idx(first_dirty_idx),
        .dirty_count(dirty_count), .nvp_rd_data(nvp_rd_data),
        .nvp_clear_dirty_bit(nvp_clear_dirty_bit),
        .nvp_clear_all_dirty(nvp_clear_all_dirty),
        .nvp_rd_addr(nvp_rd_addr),
        .nvp_restore_we(nvp_restore_we), .nvp_restore_addr(nvp_restore_addr),
        .nvp_restore_data(nvp_restore_data),
        .nv_state_we(nv_state_we), .nv_slot_sel(nv_slot_sel),
        .nv_state_addr(nv_state_addr), .nv_state_wdata(nv_state_wdata),
        .nv_state_rdata(nv_state_rdata),
        .nv_ckpt_valid(nv_ckpt_valid), .nv_active_slot(nv_active_slot),
        .nv_commit_we(nv_commit_we), .nv_commit_slot(nv_commit_slot),
        .undo_rollback_start(undo_rollback_start),
        .undo_rollback_done(undo_rollback_done),
        .undo_clear_log(undo_clear_log),
        .undo_full_req(undo_full_req),
        .stat_ckpt_count(stat_ckpt_count),
        .stat_backup_cycles(stat_backup_cycles),
        .stat_brownout_count(stat_brownout_count)
    );

    // 3. Hardware WAR-Hazard Pre-Write Undo Buffer
    war_undo_buffer u_war_undo (
        .clk(clk), .cold_rst(cold_rst),
        .dmem_write(dmem_write), .dmem_addr(dmem_addr),
        .dmem_busy(dmem_busy), .fram_raw_rdata(fram_raw_rdata),
        .undo_rollback_start(undo_rollback_start),
        .undo_rollback_done(undo_rollback_done),
        .undo_clear_log(undo_clear_log),
        .undo_full_req(undo_full_req),
        .rb_fram_we(rb_fram_we),
        .rb_fram_word_addr(rb_fram_word_addr),
        .rb_fram_wdata(rb_fram_wdata),
        .stat_undo_logs_written(stat_undo_logs_written),
        .stat_undo_rollbacks(stat_undo_rollbacks)
    );

    // 4. Unified Non-Volatile FRAM Subsystem
    nv_fram_model u_nv_fram (
        .clk(clk), .cold_rst(cold_rst),
        .nv_state_we(nv_state_we), .nv_slot_sel(nv_slot_sel),
        .nv_state_addr(nv_state_addr), .nv_state_wdata(nv_state_wdata),
        .nv_state_rdata(nv_state_rdata),
        .nv_ckpt_valid(nv_ckpt_valid), .nv_active_slot(nv_active_slot),
        .nv_commit_we(nv_commit_we), .nv_commit_slot(nv_commit_slot),
        .mem_read(dmem_read), .mem_write(dmem_write), .mem_busy(dmem_busy),
        .funct3(dmem_funct3), .addr(dmem_addr),
        .write_data(dmem_wdata), .read_data(dmem_rdata),
        .raw_word_rdata(fram_raw_rdata),
        .rb_fram_we(rb_fram_we),
        .rb_fram_word_addr(rb_fram_word_addr),
        .rb_fram_wdata(rb_fram_wdata)
    );

endmodule