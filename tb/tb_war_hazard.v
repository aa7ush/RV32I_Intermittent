`timescale 1ns / 1ps

module tb_war_hazard;

    reg        clk;
    reg        cold_rst;
    reg        por_rst;
    reg  [7:0] v_cap;

    wire [31:0] arch_pc;
    wire [31:0] debug_instr;
    wire [31:0] debug_alu_res;
    wire [5:0]  dirty_count;
    wire [31:0] stat_ckpt_count;
    wire [31:0] stat_backup_cycles;
    wire [31:0] stat_brownout_count;
    wire [31:0] stat_undo_logs_written;
    wire [31:0] stat_undo_rollbacks;

    rv32i_intermittent_top #(
        .V_MIN(8'd75),
        .V_WARN_BASE(8'd98),
        .V_THROTTLE(8'd110),
        .V_ON(8'd140)
    ) dut (
        .clk(clk),
        .cold_rst(cold_rst),
        .por_rst(por_rst),
        .v_cap(v_cap),
        .arch_pc(arch_pc),
        .debug_instr(debug_instr),
        .debug_alu_res(debug_alu_res),
        .dirty_count(dirty_count),
        .stat_ckpt_count(stat_ckpt_count),
        .stat_backup_cycles(stat_backup_cycles),
        .stat_brownout_count(stat_brownout_count),
        .stat_undo_logs_written(stat_undo_logs_written),
        .stat_undo_rollbacks(stat_undo_rollbacks)
    );

    initial clk = 1'b0;
    always #10 clk = ~clk;

    integer total_cycles;
    integer burst_cycles;
    reg     charging;

    initial begin
        $dumpfile("sim/war_hazard.vcd");
        $dumpvars(0, tb_war_hazard);

        cold_rst     = 1'b1;
        por_rst      = 1'b0;
        v_cap        = 8'd150;
        charging     = 1'b0;
        burst_cycles = 0;
        #45;
        cold_rst     = 1'b0;

        total_cycles = 0;
        while (dut.u_nv_fram.data_fram[9] !== 32'hDEAD_BEEF && total_cycles < 20000) begin
            @(posedge clk);
            total_cycles = total_cycles + 1;

            if (charging) begin
                if ((total_cycles % 2) == 0) begin
                    if (v_cap < 8'd150)
                        v_cap = v_cap + 8'd5;
                    else begin
                        charging     = 1'b0;
                        burst_cycles = 0;
                    end
                end
            end else begin
                burst_cycles = burst_cycles + 1;
                // First 2 bursts: inject sudden unwarned brownout cliff mid-epoch
                // (after 28 active cycles, right during in-place FRAM swaps!)
                if ((stat_brownout_count < 2) && (burst_cycles == 28)) begin
                    v_cap    = 8'd65; // Immediate collapse < V_MIN without V_WARN!
                    charging = 1'b1;
                end else if ((total_cycles % 2) == 0) begin
                    if (v_cap > 8'd65)
                        v_cap = v_cap - 8'd1;
                    if (v_cap <= 8'd70)
                        charging = 1'b1;
                end
            end
        end

        if (dut.u_nv_fram.data_fram[9] !== 32'hDEAD_BEEF) begin
            $display("[FAIL] WAR hazard stress run timed out at PC = 0x%08h", arch_pc);
            $finish;
        end

        if (stat_undo_rollbacks == 0) begin
            $display("[FAIL] Expected stat_undo_rollbacks > 0, got 0!");
            $finish;
        end

        if (dut.u_nv_fram.data_fram[8] !== 32'd312) begin
            $display("[FAIL] Checksum corrupted after WAR rollback! Expected 312, Got %0d",
                     dut.u_nv_fram.data_fram[8]);
            $finish;
        end

        $display("=================================================================");
        $display("[PASS] DIRECTED MID-EPOCH WAR ROLLBACK VERIFICATION PASSED!");
        $display("       FRAM[0..7] = [%0d, %0d, %0d, %0d, %0d, %0d, %0d, %0d], Sum = %0d",
                 dut.u_nv_fram.data_fram[0], dut.u_nv_fram.data_fram[1],
                 dut.u_nv_fram.data_fram[2], dut.u_nv_fram.data_fram[3],
                 dut.u_nv_fram.data_fram[4], dut.u_nv_fram.data_fram[5],
                 dut.u_nv_fram.data_fram[6], dut.u_nv_fram.data_fram[7],
                 dut.u_nv_fram.data_fram[8]);
        $display("       Hard Brownouts Injected         : %0d", stat_brownout_count);
        $display("       Clean Checkpoints Committed     : %0d", stat_ckpt_count);
        $display("       WAR Undo Log Entries Recorded   : %0d", stat_undo_logs_written);
        $display("       WAR Undo Rollbacks Executed     : %0d  <-- PROVEN NON-ZERO!", stat_undo_rollbacks);
        $display("=================================================================");
        $finish;
    end

endmodule