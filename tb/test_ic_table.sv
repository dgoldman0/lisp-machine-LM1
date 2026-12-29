// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// Standalone Verilator Unit Testbench for lm1_ic_table (64-entry 2-way SRAM)
//
// Verifies:
//   1. Reset invalidates all 64 entries (clean miss after reset).
//   2. 1-cycle synchronous lookup hit and miss timing.
//   3. 2-way same-set occupancy (two keys hashing to the exact same set
//      coexist in ways 0 and 1 without evicting each other).
//   4. Per-set 1-bit LRU eviction: touching way 0 makes way 1 the victim
//      when a 3rd colliding key installs; touching way 1 makes way 0 victim.
//   5. In-place target update on re-installing an existing (pc, shape) pair
//      overwrites the matching way without creating duplicates or evicting
//      the other way in the same set.
//   6. Full 64-entry capacity: 32 sets × 2 ways all resident simultaneously.
// ============================================================================
module test_ic_table;
    import lm1_pkg::*;

    logic            clk;
    logic            rst_n;
    logic [XLEN-1:0] lu_pc;
    logic [31:0]     lu_shape;
    logic            lu_valid;
    logic [XLEN-1:0] hit_target;
    logic            hit;
    logic            inst_valid;
    logic [XLEN-1:0] inst_pc;
    logic [31:0]     inst_shape;
    logic [XLEN-1:0] inst_target;

    lm1_ic_table u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .lu_pc      (lu_pc),
        .lu_shape   (lu_shape),
        .lu_valid   (lu_valid),
        .hit_target (hit_target),
        .hit        (hit),
        .inst_valid (inst_valid),
        .inst_pc    (inst_pc),
        .inst_shape (inst_shape),
        .inst_target(inst_target)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    int errors = 0;

    task automatic do_install(
        input logic [XLEN-1:0] pc,
        input logic [31:0]     shp,
        input logic [XLEN-1:0] tgt
    );
        // Cycle 0: assert inst_valid (probe read)
        @(negedge clk);
        inst_valid  = 1'b1;
        inst_pc     = pc;
        inst_shape  = shp;
        inst_target = tgt;
        @(posedge clk);
        // Cycle 1: deassert inst_valid while SRAM write completes
        @(negedge clk);
        inst_valid  = 1'b0;
        inst_pc     = '0;
        inst_shape  = '0;
        inst_target = '0;
        @(posedge clk);
    endtask

    task automatic check_lookup(
        input logic [XLEN-1:0] pc,
        input logic [31:0]     shp,
        input logic            exp_hit,
        input logic [XLEN-1:0] exp_tgt,
        input string           label
    );
        @(negedge clk);
        lu_valid = 1'b1;
        lu_pc    = pc;
        lu_shape = shp;
        @(posedge clk);
        @(negedge clk);
        lu_valid = 1'b0;
        if (hit !== exp_hit) begin
            $display("FAIL [%s]: hit=%0b expected=%0b (pc=%h shp=%h)",
                     label, hit, exp_hit, pc, shp);
            errors++;
        end else if (exp_hit && (hit_target !== exp_tgt)) begin
            $display("FAIL [%s]: target=%h expected=%h (pc=%h shp=%h)",
                     label, hit_target, exp_tgt, pc, shp);
            errors++;
        end
        @(posedge clk);
    endtask

    initial begin
        rst_n       = 1'b0;
        lu_pc       = '0;
        lu_shape    = '0;
        lu_valid    = 1'b0;
        inst_valid  = 1'b0;
        inst_pc     = '0;
        inst_shape  = '0;
        inst_target = '0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // 1. Clean miss after reset
        check_lookup(64'h1000, 32'd1, 1'b0, 64'd0, "reset_miss");

        // 2. Same-set 2-way occupancy: shapes 1 and 33 share set (pc[6:2] ^ 1)
        do_install(64'h1000, 32'd1,  64'hAAAA_0001);
        do_install(64'h1000, 32'd33, 64'hAAAA_0033);
        check_lookup(64'h1000, 32'd33, 1'b1, 64'hAAAA_0033, "way1_hit");
        // Touch way 0 (shape 1) so way 1 (shape 33) becomes LRU
        check_lookup(64'h1000, 32'd1,  1'b1, 64'hAAAA_0001, "way0_hit_touch");

        // 3. 3rd colliding key (shape 65 -> same set) evicts LRU (shape 33)
        do_install(64'h1000, 32'd65, 64'hAAAA_0065);
        check_lookup(64'h1000, 32'd1,  1'b1, 64'hAAAA_0001, "way0_survived_lru");
        check_lookup(64'h1000, 32'd65, 1'b1, 64'hAAAA_0065, "way1_new_hit");
        check_lookup(64'h1000, 32'd33, 1'b0, 64'd0,         "lru_evicted_miss");

        // 4. Touch way 1 (shape 65) so way 0 (shape 1) becomes LRU, then evict way 0
        check_lookup(64'h1000, 32'd65, 1'b1, 64'hAAAA_0065, "way1_touch");
        do_install(64'h1000, 32'd97, 64'hAAAA_0097);
        check_lookup(64'h1000, 32'd65, 1'b1, 64'hAAAA_0065, "way1_survived_lru");
        check_lookup(64'h1000, 32'd97, 1'b1, 64'hAAAA_0097, "way0_new_hit");
        check_lookup(64'h1000, 32'd1,  1'b0, 64'd0,         "way0_evicted_miss");

        // 5. In-place update of existing entry (shape 65) preserves other way (shape 97)
        do_install(64'h1000, 32'd65, 64'hBBBB_0065);
        check_lookup(64'h1000, 32'd65, 1'b1, 64'hBBBB_0065, "inplace_updated");
        check_lookup(64'h1000, 32'd97, 1'b1, 64'hAAAA_0097, "inplace_kept_peer");

        // 6. Full 64-entry capacity: 32 sets × 2 ways (full 64-bit PC & target)
        @(negedge clk); rst_n = 1'b0;
        repeat (2) @(posedge clk);
        @(negedge clk); rst_n = 1'b1;
        @(posedge clk);

        for (int s = 0; s < 32; s++) begin
            do_install(64'hDEAD_0000_0000_2000 + (64'(s) << 2), 32'd0,  64'h1111_0000_0000_0000 + 64'(s));
            do_install(64'hDEAD_0000_0000_2000 + (64'(s) << 2), 32'd32, 64'h2222_0000_0000_0000 + 64'(s));
        end
        for (int s = 0; s < 32; s++) begin
            check_lookup(64'hDEAD_0000_0000_2000 + (64'(s) << 2), 32'd0,  1'b1,
                         64'h1111_0000_0000_0000 + 64'(s), "cap64_way0");
            check_lookup(64'hDEAD_0000_0000_2000 + (64'(s) << 2), 32'd32, 1'b1,
                         64'h2222_0000_0000_0000 + 64'(s), "cap64_way1");
        end

        if (errors == 0) begin
            $display("PASS: lm1_ic_table 64-entry 2-way SRAM unit test (all checks passed)");
            $finish;
        end else begin
            $display("FAIL: %0d errors", errors);
            $fatal(1, "lm1_ic_table test failed");
        end
    end

endmodule
