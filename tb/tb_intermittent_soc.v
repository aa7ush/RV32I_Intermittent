`timescale 1ns / 1ps

module tb_intermittent_soc;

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

    reg [31:0] golden_mem [0:9];
    integer    k;
    integer    total_cycles;
    integer    seed;
    reg        charging_mode;

    initial begin
        $dumpfile("sim/intermittent_soc.vcd");
        $dumpvars(0, tb_intermittent_soc);

        seed = 32'h2026_1201;

        // =====================================================================
        // PHASE 1: CONTINUOUS POWER GOLDEN EXECUTION
        // =====================================================================
        cold_rst = 1'b1;
        por_rst  = 1'b0;
        v_cap    = 8'd200;
        #45;
        cold_rst = 1'b0;

        total_cycles = 0;
        while (dut.u_nv_fram.data_fram[9] !== 32'hDEAD_BEEF && total_cycles < 5000) begin
            @(posedge clk);
            total_cycles = total_cycles + 1;
        end

        if (dut.u_nv_fram.data_fram[9] !== 32'hDEAD_BEEF) begin
            $display("[FAIL] Golden continuous run timed out at PC = 0x%08h", arch_pc);
            $finish;
        end

        for (k = 0; k < 10; k = k + 1)
            golden_mem[k] = dut.u_nv_fram.data_fram[k];

        $display("=================================================================");
        $display("[PASS] PHASE 1 (Continuous Golden) completed in %0d cycles.", total_cycles);
        $display("       Sorted FRAM[0..7] = [%0d, %0d, %0d, %0d, %0d, %0d, %0d, %0d]",
                 golden_mem[0], golden_mem[1], golden_mem[2], golden_mem[3],
                 golden_mem[4], golden_mem[5], golden_mem[6], golden_mem[7]);
        $display("       Checksum FRAM[8]  = %0d", golden_mem[8]);
        $display("=================================================================");

        // =====================================================================
        // PHASE 2: ERRATIC INTERMITTENT ENERGY-HARVESTING STRESS TEST
        // =====================================================================
        cold_rst      = 1'b1;
        v_cap         = 8'd145;
        charging_mode = 1'b0;
        #45;
        cold_rst      = 1'b0;

        total_cycles = 0;
        while (dut.u_nv_fram.data_fram[9] !== 32'hDEAD_BEEF && total_cycles < 25000) begin
            @(posedge clk);
            total_cycles = total_cycles + 1;

            if (charging_mode) begin
                if ((total_cycles % 2) == 0) begin
                    if (v_cap < 8'd145)
                        v_cap = v_cap + 8'd4;
                    else
                        charging_mode = 1'b0;
                end
            end else if ((total_cycles % 2) == 0) begin
                if ((v_cap < 8'd105) && (($random(seed) & 32'h1F) == 32'd0))
                    v_cap = 8'd65;
                else if (v_cap > 8'd65)
                    v_cap = v_cap - 8'd1;

                if (v_cap <= 8'd70)
                    charging_mode = 1'b1;
            end
        end

        if (dut.u_nv_fram.data_fram[9] !== 32'hDEAD_BEEF) begin
            $display("[FAIL] Intermittent stress run timed out at PC = 0x%08h | state=%0d v_cap=%0d ckpts=%0d brownouts=%0d rollbacks=%0d",
                     arch_pc, dut.u_nvp_ctrl.state, v_cap, stat_ckpt_count, stat_brownout_count, stat_undo_rollbacks);
            $finish;
        end

        for (k = 0; k < 10; k = k + 1) begin
            if (dut.u_nv_fram.data_fram[k] !== golden_mem[k]) begin
                $display("[FAIL] FRAM Mismatch at word[%0d]: Expected %0d, Got %0d",
                         k, golden_mem[k], dut.u_nv_fram.data_fram[k]);
                $finish;
            end
        end

        $display("[PASS] PHASE 2 (Intermittent Power-Failure Stress) 100%% BIT-EXACT MATCH!");
        $display("       Sorted FRAM[0..7] = [%0d, %0d, %0d, %0d, %0d, %0d, %0d, %0d]",
                 dut.u_nv_fram.data_fram[0], dut.u_nv_fram.data_fram[1],
                 dut.u_nv_fram.data_fram[2], dut.u_nv_fram.data_fram[3],
                 dut.u_nv_fram.data_fram[4], dut.u_nv_fram.data_fram[5],
                 dut.u_nv_fram.data_fram[6], dut.u_nv_fram.data_fram[7]);
        $display("       Checksum FRAM[8]  = %0d", dut.u_nv_fram.data_fram[8]);
        $display("-----------------------------------------------------------------");
        $display("IEEE PAPER TELEMETRY SUMMARY:");
        $display("  Total Wall-Clock Cycles (incl. sleep/recharge) : %0d", total_cycles);
        $display("  Clean Checkpoints Committed                    : %0d", stat_ckpt_count);
        $display("  Total Differential Backup Cycles               : %0d", stat_backup_cycles);
        $display("  Avg Backup Cycles per Checkpoint               : %0d",
                 (stat_ckpt_count > 0) ? (stat_backup_cycles / stat_ckpt_count) : 0);
        $display("  Hard Brownout Collapses Survived               : %0d", stat_brownout_count);
        $display("  WAR Undo Log Entries Recorded                  : %0d", stat_undo_logs_written);
        $display("  WAR Undo Rollbacks Executed on Reboot          : %0d", stat_undo_rollbacks);
        $display("=================================================================");
        $finish;
    end

endmodule