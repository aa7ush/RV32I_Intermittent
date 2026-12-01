# RV32I_Intermittent: Battery-Free, Intermittent-Computing 5-Stage RV32I SoC

A synthesizable, battery-free **RISC-V (`RV32I`) System-on-Chip (SoC)** engineered for energy-harvesting sensor nodes operating under erratic ambient power. The architecture eliminates full-state checkpoint thrashing and silent sub-epoch memory corruption via four hardware-enforced mechanisms:

1. **Dynamic Energy-Aware Pipeline Throttling (`hazard_throttle_unit.v`):** Modulates `IF`/`ID` fetch-issue duty cycles proportionally to instantaneous reservoir capacitor voltage (`v_cap[7:0]`), extending brownout ride-through windows without software intervention.
2. **Dynamic $V_{\text{WARN}}$ Threshold Scaling (`nvp_controller.v`):** Computes the emergency backup voltage trigger dynamically from the exact population count of dirty architectural registers ($N_{\text{dirty}}$), avoiding premature checkpoints on light workloads while guaranteeing atomic state serialization when all 31 general-purpose registers are modified.
3. **Differential Dirty-Bit Register File (`regfile_dirty.v`):** Tracks modified architectural registers (`x1`–`x31`) via a 31-bit hardware dirty vector (`reg_dirty[31:1]`), streaming only mutated registers to non-volatile FRAM during power loss.
4. **Hardware WAR Idempotency Guard (`war_undo_buffer.v`):** Intercepts non-volatile store instructions in the `MEM` stage using a 16-entry Content-Addressable Memory (CAM) backed by a non-volatile Pre-Write Undo Log, enforcing bit-exact memory rollback across mid-epoch brownouts.

---

## System Architecture

```text
                       v_cap[7:0] (10 mV/LSB)
                                 |
          +----------------------+----------------------+
          |                                             |
          v                                             v
+-------------------+                         +-------------------+
|   NVP Controller  |---- pipe_freeze ------->|  5-Stage RV32I    |
|  (8-State FSM &   |---- drain_req --------->|  Pipelined Core   |
|  Dynamic V_WARN)  |<--- reg_dirty[31:1] ----| (regfile_dirty &  |
+-------------------+                         |  throttle_unit)   |
          |                                   +-------------------+
          | Checkpoint / Restore Bus                    |
          v                                             | MEM Stage Store
+-------------------+                                   v
|   Unified 16 KB   |<--- Atomic Rollback ----+-------------------+
|   NV-FRAM Model   |                         |  WAR Undo Buffer  |
| (Ping-Pong Banks) |<--- First-Touch Log ----|  (16-Entry CAM)   |
+-------------------+                         +-------------------+
```

### NVP Controller 8-State Persistence FSM
* **`S_BOOT_CHECK` (`3'd0`):** Inspects FRAM magic signature (`32'hA5A5_5A5A`) and active ping-pong bank pointer on cold/brownout reset.
* **`S_RESTORE_REG` (`3'd1`):** Sequentially restores `x1`–`x31` from the active ping-pong FRAM state page.
* **`S_RESTORE_PC` (`3'd2`):** Restores the saved Program Counter (`pc_restore`) and clears `reg_dirty[31:1]`.
* **`S_UNDO_ROLLBACK` (`3'd3`):** Replays valid `{addr, old_data}` entries from `war_undo_buffer` back into FRAM data memory to revert partial-epoch stores.
* **`S_RUN` (`3'd4`):** Normal 5-stage RV32I execution with single-cycle CAM first-touch store logging and zero-stall coalescing on repeated writes.
* **`S_DRAIN_PIPE` (`3'd5`):** Halts new instruction fetches (`drain_req = 1`) and waits for in-flight `ID`/`EX`/`MEM` instructions to retire cleanly (`pipe_empty = 1`).
* **`S_BACKUP_REG` (`3'd6`):** Priority-encodes the lowest set bit in `reg_dirty[31:1]`, writes `{reg_idx, reg_val}` to the inactive FRAM state bank, and clears the dirty bit.
* **`S_COMMIT_CKPT` (`3'd7`):** Atomically writes `PC`, toggles the ping-pong bank pointer, and invalidates the 16-entry WAR undo log in one cycle.

---

## Repository Structure

```text
RV32I_Intermittent/
+-- docs/
¦   +-- architecture_spec.md          # Detailed FSM encodings, capacitor physics, & FRAM memory map
+-- rtl/
¦   +-- core/                         # 5-Stage RV32I Core & Energy-Aware Hazard/Dirty Tracking
¦   ¦   +-- alu.v
¦   ¦   +-- alu_control.v
¦   ¦   +-- control.v
¦   ¦   +-- forwarding_unit.v
¦   ¦   +-- hazard_throttle_unit.v
¦   ¦   +-- imem.v
¦   ¦   +-- imm_gen.v
¦   ¦   +-- regfile_dirty.v
¦   ¦   +-- rv32i_core_intermittent.v
¦   +-- nvp/                          # Non-Volatile Persistence & WAR Idempotency Subsystems
¦   ¦   +-- nv_fram_model.v
¦   ¦   +-- nvp_controller.v
¦   ¦   +-- war_undo_buffer.v
¦   +-- top/
¦       +-- rv32i_intermittent_top.v  # Top-level SoC integration
+-- sw/
¦   +-- firmware/
¦       +-- program.hex               # Machine-code test firmware image
+-- synth/
¦   +-- sky130/                       # Yosys 130nm ASIC Gate-Equivalent (GE) scripts & reports
¦   ¦   +-- ge_full_soc_report.txt
¦   ¦   +-- ge_logic_only_report.txt
¦   ¦   +-- run_yosys_ge.ys
¦   +-- vivado_artix7/                # AMD Vivado 2026.2 constraints, Tcl script, & post-route reports
¦       +-- constraints.xdc
¦       +-- run_synth.tcl
¦       +-- reports/
+-- tb/                               # Icarus Verilog Verification & Stress Testbenches
    +-- power_trace_gen.v
    +-- tb_intermittent_soc.v
    +-- tb_war_hazard.v
```

---

## Hardware Implementation & Verification Results

### 1. Post-Implementation FPGA Metrics (Xilinx Artix-7 `xc7a35tcpg236-1`, Vivado 2026.2)
* **Timing Closure:** Target clock `20.00 ns` ($50.00\text{ MHz}$); Worst Negative Slack $\text{WNS} = +3.136\text{ ns}$ ($F_{\max} = 59.30\text{ MHz}$); Worst Hold Slack $\text{WHS} = +0.072\text{ ns}$ (**0 timing violations**).
* **Logic-Only Footprint (excluding behavioral FRAM array):** `3,816` Slice LUTs (`18.35%` of Artix-7 35T), with `u_nvp_ctrl` occupying `197` LUTs (`5.16%`) and `u_war_undo` occupying `555` LUTs (`14.54%`).

### 2. 130nm ASIC Gate-Equivalent Area Breakdown (Yosys `abc -g NAND`, `sky130_fd_sc_hd` Equivalent)

| Hierarchical Module | `$_NAND_` | `$_NOT_` | `DFF` / `DFFE` | Gate Equivalents (GE) | Est. `sky130` Area ($\mu\text{m}^2$) | Share of Logic SoC |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`u_core` (`rv32i_core_intermittent`)** | 15,058 | 9,502 | 31 / 1,618 | **33,696.5 GE** | **126,483 $\mu\text{m}^2$** | **74.13%** |
| **`u_war_undo` (`war_undo_buffer`)** | 2,260 | 3,028 | 1 / 766 | **9,899.0 GE** | **37,157 $\mu\text{m}^2$** | **21.78%** |
| **`u_nvp_ctrl` (`nvp_controller`)** | 694 | 570 | 6 / 99 | **1,850.5 GE** | **6,946 $\mu\text{m}^2$** | **4.07%** |
| **Top-Level Glue (`rv32i_intermittent_top`)** | 6 | 5 | 0 / 0 | **9.8 GE** | **37 $\mu\text{m}^2$** | **0.02%** |
| **Total Logic SoC (excl. FRAM Macro)** | **18,018** | **13,105** | **38 / 2,483** | **45,455.8 GE** | **170,623 $\mu\text{m}^2$ ($0.171\text{ mm}^2$)** | **100.00%** |

*(Standard VLSI cell weights: 2-input `NAND` = $1.0\text{ GE}$, `NOT` = $0.75\text{ GE}$, `DFF` = $6.0\text{ GE}$, `DFFE` = $7.0\text{ GE}$; SkyWater 130nm `sky130_fd_sc_hd__nand2_1` = $3.7536\ \mu\text{m}^2$.)*

### 3. Intermittent Power & WAR Rollback Verification
* **Sub-Epoch WAR Hazard Stress Test (`tb_war_hazard.v`):** Injected **14 consecutive mid-epoch brownouts** interrupting in-place read-modify-write memory accumulation loops; verified 100% deterministic undo-log rollback and bit-exact final memory state (`Sum = 312`).
* **Stochastic Harvester Trace Test (`tb_intermittent_soc.v`):** Verified livelock-free forward execution across randomized capacitor charge/discharge cycles with dynamic $V_{\text{WARN}}$ scaling.

---

## Quick Start: Simulation & Synthesis

### Run RTL Verification (Icarus Verilog)
```powershell
# 1. WAR Idempotency & Mid-Epoch Rollback Verification
iverilog -o sim/war_test.vvp rtl/core/*.v rtl/nvp/*.v rtl/top/*.v tb/tb_war_hazard.v
vvp sim/war_test.vvp

# 2. Full-System Stochastic Brownout Verification
iverilog -o sim/soc_test.vvp rtl/core/*.v rtl/nvp/*.v rtl/top/*.v tb/power_trace_gen.v tb/tb_intermittent_soc.v
vvp sim/soc_test.vvp
```

### Run 130nm ASIC Gate-Equivalent Synthesis (Yosys)
```powershell
yosys -s synth/sky130/run_yosys_ge.ys
```

### Run Artix-7 FPGA Implementation (AMD Vivado)
```powershell
vivado -mode batch -source synth/vivado_artix7/run_synth.tcl
```
