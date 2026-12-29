// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Inline Cache (IC) Table — 64-Entry 2-Way Set-Associative SRAM
//
// Maps (callsite_pc, shape_id) → code_target for CALL.IC and TAILCALL.IC.
//
// Organization (spec/03-core.md § 5.2):
//   - 32 sets × 2 ways = 64 entries total
//   - Indexed by callsite_pc[6:2] ^ shape_id[4:0]
//   - Each way is backed by a single-port synchronous SRAM macro
//     (lm1_sram_sp, 32 × 160 bits = 640 B/way, 1.25 KiB total) storing
//     {pc[63:0], shape[31:0], target[63:0]}.
//   - Valid bits (2 × 32 FFs) and 1-bit per-set LRU (32 FFs) live in
//     resettable flip-flops so the SRAM macros require no async reset.
//
// Timing:
//   - Lookup (1-cycle synchronous read): assert lu_valid with (lu_pc,
//     lu_shape) in S_HDR_WAIT (cycle T); hit and hit_target are valid in
//     S_IC_DISPATCH (cycle T+1), and a hit updates the set's LRU bit.
//   - Install (2-cycle read-modify-write): assert inst_valid for 1 cycle
//     with (inst_pc, inst_shape, inst_target).  Cycle T probes both ways
//     of the target set; cycle T+1 updates an existing matching entry in
//     place, fills an empty way, or evicts the LRU way.  Because
//     lm1_control returns to S_FETCH after OP_IC_INSTALL, the write phase
//     completes cleanly before any subsequent lookup or install.
// ============================================================================
module lm1_ic_table
    import lm1_pkg::*;
#(
    parameter int NUM_SETS = 32
)
(
    input  logic               clk,
    input  logic               rst_n,

    // Lookup (1-cycle synchronous read: cycle T request -> cycle T+1 result)
    input  logic [XLEN-1:0]    lu_pc,
    input  logic [31:0]        lu_shape,
    input  logic               lu_valid,
    output logic [XLEN-1:0]    hit_target,
    output logic               hit,

    // Install (1-cycle trigger, 2-cycle probe + SRAM write)
    input  logic               inst_valid,
    input  logic [XLEN-1:0]    inst_pc,
    input  logic [31:0]        inst_shape,
    input  logic [XLEN-1:0]    inst_target
);

    localparam int SET_W   = $clog2(NUM_SETS);
    localparam int ENTRY_W = XLEN + 32 + XLEN;     // 160 bits = 20 bytes
    localparam int BE_W    = ENTRY_W / 8;

    // ---------------------------------------------------------------
    // Set index hash: mixes instruction word bits with shape ID so
    // polymorphic callsites and nearby callsites spread across sets.
    // ---------------------------------------------------------------
    function automatic logic [SET_W-1:0] ic_set_index(
        input logic [XLEN-1:0] pc_i,
        input logic [31:0]     shape_i
    );
        return pc_i[SET_W+1:2] ^ shape_i[SET_W-1:0];
    endfunction

    logic [SET_W-1:0] lu_idx, inst_idx;
    assign lu_idx   = ic_set_index(lu_pc, lu_shape);
    assign inst_idx = ic_set_index(inst_pc, inst_shape);

    // ---------------------------------------------------------------
    // Resettable metadata (valid bitmasks + per-set 1-bit LRU) and
    // shared 1-cycle request pipeline registers.
    // ---------------------------------------------------------------
    logic [NUM_SETS-1:0] valid0, valid1;
    logic [NUM_SETS-1:0] lru;              // 0 = way 0 is LRU victim, 1 = way 1

    logic                lu_valid_q;
    logic                pend_inst;
    logic [SET_W-1:0]    req_idx;
    logic [XLEN-1:0]     req_pc;
    logic [31:0]         req_shape;
    logic [XLEN-1:0]     pend_target;

    // ---------------------------------------------------------------
    // Way SRAMs (32 × 160 bits each = 1.25 KiB total, no async reset)
    // ---------------------------------------------------------------
    logic               w0_en, w0_we;
    logic               w1_en, w1_we;
    logic [SET_W-1:0]   sram_addr;
    logic [ENTRY_W-1:0] sram_wdata;
    logic [ENTRY_W-1:0] w0_rdata, w1_rdata;

    lm1_sram_sp #(
        .DEPTH      (NUM_SETS),
        .DATA_WIDTH (ENTRY_W)
    ) u_way0 (
        .clk   (clk),
        .en    (w0_en),
        .we    (w0_we),
        .be    ({BE_W{1'b1}}),
        .addr  (sram_addr),
        .wdata (sram_wdata),
        .rdata (w0_rdata)
    );

    lm1_sram_sp #(
        .DEPTH      (NUM_SETS),
        .DATA_WIDTH (ENTRY_W)
    ) u_way1 (
        .clk   (clk),
        .en    (w1_en),
        .we    (w1_we),
        .be    ({BE_W{1'b1}}),
        .addr  (sram_addr),
        .wdata (sram_wdata),
        .rdata (w1_rdata)
    );

    // ---------------------------------------------------------------
    // Tag match on synchronous SRAM outputs (valid for both lookup
    // hit evaluation and install duplicate detection).
    // ---------------------------------------------------------------
    logic [XLEN-1:0] w0_pc, w1_pc;
    logic [31:0]     w0_shape, w1_shape;
    logic [XLEN-1:0] w0_target, w1_target;

    assign {w0_pc, w0_shape, w0_target} = w0_rdata;
    assign {w1_pc, w1_shape, w1_target} = w1_rdata;

    logic match0, match1;
    assign match0 = valid0[req_idx] && (w0_pc == req_pc) && (w0_shape == req_shape);
    assign match1 = valid1[req_idx] && (w1_pc == req_pc) && (w1_shape == req_shape);

    // Lookup result (valid on cycle T+1 after lu_valid on cycle T)
    assign hit        = lu_valid_q && (match0 || match1);
    assign hit_target = match0 ? w0_target : w1_target;

    // ---------------------------------------------------------------
    // Way selection for pending install write (cycle T+1):
    //   1. Overwrite matching (pc, shape) way in place (no duplicates)
    //   2. Fill an invalid way if one is free
    //   3. Otherwise evict the LRU way
    // ---------------------------------------------------------------
    logic inst_way;
    always_comb begin
        if (match0)
            inst_way = 1'b0;
        else if (match1)
            inst_way = 1'b1;
        else if (!valid0[req_idx])
            inst_way = 1'b0;
        else if (!valid1[req_idx])
            inst_way = 1'b1;
        else
            inst_way = lru[req_idx];
    end

    // ---------------------------------------------------------------
    // SRAM port arbitration
    // ---------------------------------------------------------------
    assign sram_wdata = {req_pc, req_shape, pend_target};

    always_comb begin
        w0_en     = 1'b0;
        w0_we     = 1'b0;
        w1_en     = 1'b0;
        w1_we     = 1'b0;
        sram_addr = '0;

        if (pend_inst) begin
            // Write phase of pending install
            sram_addr = req_idx;
            w0_en     = ~inst_way;
            w0_we     = ~inst_way;
            w1_en     = inst_way;
            w1_we     = inst_way;
        end else if (inst_valid) begin
            // Probe read phase of new install
            sram_addr = inst_idx;
            w0_en     = 1'b1;
            w1_en     = 1'b1;
        end else if (lu_valid) begin
            // Synchronous 2-way lookup read
            sram_addr = lu_idx;
            w0_en     = 1'b1;
            w1_en     = 1'b1;
        end
    end

    // ---------------------------------------------------------------
    // Sequential control, valid bitmasks, and LRU updates
    // ---------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid0      <= '0;
            valid1      <= '0;
            lru         <= '0;
            lu_valid_q  <= 1'b0;
            pend_inst   <= 1'b0;
            req_idx     <= '0;
            req_pc      <= '0;
            req_shape   <= '0;
            pend_target <= '0;
        end else begin
            // Update LRU on lookup hit
            if (lu_valid_q && (match0 || match1)) begin
                lru[req_idx] <= match0 ? 1'b1 : 1'b0;
            end

            // Complete pending install write
            if (pend_inst) begin
                if (!inst_way) begin
                    valid0[req_idx] <= 1'b1;
                    lru[req_idx]    <= 1'b1;
                end else begin
                    valid1[req_idx] <= 1'b1;
                    lru[req_idx]    <= 1'b0;
                end
                pend_inst  <= 1'b0;
                lu_valid_q <= 1'b0;
            end else if (inst_valid) begin
                // Latch install metadata during SRAM probe cycle
                pend_inst   <= 1'b1;
                lu_valid_q  <= 1'b0;
                req_idx     <= inst_idx;
                req_pc      <= inst_pc;
                req_shape   <= inst_shape;
                pend_target <= inst_target;
            end else if (lu_valid) begin
                // Latch lookup key during SRAM read cycle
                lu_valid_q <= 1'b1;
                req_idx    <= lu_idx;
                req_pc     <= lu_pc;
                req_shape  <= lu_shape;
            end else begin
                lu_valid_q <= 1'b0;
            end
        end
    end

endmodule
