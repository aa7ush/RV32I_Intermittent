`timescale 1ns / 1ps

module hazard_throttle_unit (
    input  wire [4:0] if_id_rs1,
    input  wire [4:0] if_id_rs2,
    input  wire [4:0] id_ex_rd,
    input  wire       id_ex_mem_read,
    input  wire       id_ex_branch,
    input  wire       id_ex_jump,
    input  wire       id_ex_jalr,
    input  wire       pc_src_taken,

    // NVP Energy & Drain Controls
    input  wire       energy_throttle, // High when v_cap enters low-energy warning band
    input  wire       drain_hold,      // High during DRAIN_PIPE state
    input  wire       mem_busy,        // High when MEM stage is logging a WAR undo entry

    output wire       stall_if,
    output wire       stall_id,
    output wire       flush_id,
    output wire       flush_ex
);

    wire load_use_hazard = id_ex_mem_read && (id_ex_rd != 5'd0) &&
                           ((id_ex_rd == if_id_rs1) || (id_ex_rd == if_id_rs2));

    // When energy_throttle is active, stall IF on unresolved control-flow in EX
    // to eliminate speculative fetch energy on squashed instructions.
    wire spec_branch_hold = energy_throttle && (id_ex_branch || id_ex_jump || id_ex_jalr);

    assign stall_if = load_use_hazard || drain_hold || spec_branch_hold || mem_busy;
    assign stall_id = load_use_hazard || mem_busy;
    assign flush_id = pc_src_taken || (drain_hold && !mem_busy);
    assign flush_ex = (load_use_hazard || pc_src_taken) && !mem_busy;

endmodule