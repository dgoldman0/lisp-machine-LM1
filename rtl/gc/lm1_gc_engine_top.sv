// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 GC Engine Top — Cluster-Level Movement Engine Controller (Rev 0.2)
//
// Wraps the three movement engines (scanner, copier, fixup) and presents a
// unified command and 64-byte burst memory interface to the cluster / NoC.
//
// Revision 0.2 upgrades:
//   - Passes shared_base/shared_limit (default 0..0x0001_0000_0000) to
//     copier and fixup for Rule 3 metadata bit [63:51] clearing.
//   - Propagates mem_rd_ready backpressure and mem_wr_ack home-acknowledged
//     completion (Rule 4) so busy never clears until the final home ack.
//   - Exposes 64-byte (8-word) burst framing signals (mem_wr_burst_len,
//     mem_wr_burst_beat, mem_wr_burst_last) for NoC VC1 burst transfers.
// ============================================================================
module lm1_gc_engine_top
    import lm1_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,

    // --- Command interface (from core / tile) ---
    input  logic               cmd_valid,
    input  logic [3:0]         cmd_op,
    input  logic [XLEN-1:0]   cmd_arg0,       // region base  / src_base
    input  logic [XLEN-1:0]   cmd_arg1,       // region size  / dst_base
    input  logic [XLEN-1:0]   cmd_arg2,       // copy/compact: region size
    output logic               cmd_ready,
    output logic               busy,

    // --- Shared-heap range (Rule 3) ---
    input  logic [XLEN-1:0]   shared_base,
    input  logic [XLEN-1:0]   shared_limit,

    // --- Optional forwarding-region override (for standalone fixup) ---
    input  logic               cfg_fwd_override,
    input  logic [XLEN-1:0]   cfg_fwd_base,
    input  logic [XLEN-1:0]   cfg_fwd_end,

    // --- Memory port (cluster SRAM Port B or NoC VC1 master) ---
    output logic               mem_rd_en,
    output logic [XLEN-1:0]   mem_rd_addr,
    input  logic               mem_rd_ready,
    input  logic [XLEN-1:0]   mem_rd_data,
    input  logic               mem_rd_valid,

    output logic               mem_wr_en,
    output logic [XLEN-1:0]   mem_wr_addr,
    output logic [XLEN-1:0]   mem_wr_data,
    output logic [3:0]         mem_wr_burst_len,
    output logic [2:0]         mem_wr_burst_beat,
    output logic               mem_wr_burst_last,
    input  logic               mem_wr_ready,
    input  logic               mem_wr_ack,

    // --- Scanner result output (ref discovery) ---
    output logic               scan_res_valid,
    output logic [XLEN-1:0]   scan_res_obj,
    output logic [15:0]        scan_res_field,
    output logic [XLEN-1:0]   scan_res_ref,
    input  logic               scan_res_ready,

    // --- Copier destination pointer (for runtime visibility) ---
    output logic [XLEN-1:0]   copy_dst_ptr
);

    // ---------------------------------------------------------------
    // Internal engine wires
    // ---------------------------------------------------------------

    // Scanner
    logic sc_cmd_valid, sc_cmd_ready, sc_busy;
    logic sc_mem_rd_en, sc_mem_rd_ready, sc_mem_rd_valid;
    logic [XLEN-1:0] sc_mem_rd_addr, sc_mem_rd_data;

    // Copier
    logic cp_cmd_valid, cp_cmd_ready, cp_busy;
    logic cp_mem_rd_en, cp_mem_rd_ready, cp_mem_rd_valid;
    logic cp_mem_wr_en, cp_mem_wr_ready, cp_mem_wr_ack;
    logic [3:0] cp_mem_wr_burst_len;
    logic [2:0] cp_mem_wr_burst_beat;
    logic       cp_mem_wr_burst_last;
    logic [XLEN-1:0] cp_mem_rd_addr, cp_mem_rd_data;
    logic [XLEN-1:0] cp_mem_wr_addr, cp_mem_wr_data;

    // Fixup
    logic fx_cmd_valid, fx_cmd_ready, fx_busy;
    logic fx_mem_rd_en, fx_mem_rd_ready, fx_mem_rd_valid;
    logic fx_mem_wr_en, fx_mem_wr_ready, fx_mem_wr_ack;
    logic [XLEN-1:0] fx_mem_rd_addr, fx_mem_rd_data;
    logic [XLEN-1:0] fx_mem_wr_addr, fx_mem_wr_data;

    // ---------------------------------------------------------------
    // Busy and ready signals
    // ---------------------------------------------------------------
    assign busy      = sc_busy | cp_busy | fx_busy;
    assign cmd_ready = !busy;

    // ---------------------------------------------------------------
    // Latch copier source region for fixup bounds checking
    // ---------------------------------------------------------------
    logic [XLEN-1:0] fwd_region_base, fwd_region_end;
    logic [XLEN-1:0] eff_fwd_base, eff_fwd_end;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fwd_region_base <= '0;
            fwd_region_end  <= '0;
        end else if (cmd_valid && cmd_ready &&
                     (cmd_op == GC_CMD_COPY || cmd_op == GC_CMD_COMPACT)) begin
            fwd_region_base <= cmd_arg0;
            fwd_region_end  <= cmd_arg0 + cmd_arg2;
        end
    end

    assign eff_fwd_base = cfg_fwd_override ? cfg_fwd_base : fwd_region_base;
    assign eff_fwd_end  = cfg_fwd_override ? cfg_fwd_end  : fwd_region_end;

    // ---------------------------------------------------------------
    // Command dispatch
    // ---------------------------------------------------------------
    always_comb begin
        sc_cmd_valid = 1'b0;
        cp_cmd_valid = 1'b0;
        fx_cmd_valid = 1'b0;

        if (cmd_valid && cmd_ready) begin
            case (cmd_op)
                GC_CMD_SCAN:    sc_cmd_valid = 1'b1;
                GC_CMD_COPY:    cp_cmd_valid = 1'b1;
                GC_CMD_FIXUP:   fx_cmd_valid = 1'b1;
                GC_CMD_COMPACT: cp_cmd_valid = 1'b1;
                default: ;
            endcase
        end
    end

    // ---------------------------------------------------------------
    // Read arbiter — fixed priority (scanner > copier > fixup)
    // Records the granted engine on handshake so multi-cycle NoC reads
    // route mem_rd_valid back accurately.
    // ---------------------------------------------------------------
    typedef enum logic [1:0] {
        RD_GRANT_NONE = 2'd0,
        RD_GRANT_SC   = 2'd1,
        RD_GRANT_CP   = 2'd2,
        RD_GRANT_FX   = 2'd3
    } rd_grant_t;

    rd_grant_t rd_grant_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_grant_r <= RD_GRANT_NONE;
        end else if (mem_rd_en && mem_rd_ready) begin
            if (sc_mem_rd_en)
                rd_grant_r <= RD_GRANT_SC;
            else if (cp_mem_rd_en)
                rd_grant_r <= RD_GRANT_CP;
            else if (fx_mem_rd_en)
                rd_grant_r <= RD_GRANT_FX;
        end
    end

    always_comb begin
        mem_rd_en       = 1'b0;
        mem_rd_addr     = '0;
        sc_mem_rd_ready = 1'b0;
        cp_mem_rd_ready = 1'b0;
        fx_mem_rd_ready = 1'b0;

        if (sc_mem_rd_en) begin
            mem_rd_en       = 1'b1;
            mem_rd_addr     = sc_mem_rd_addr;
            sc_mem_rd_ready = mem_rd_ready;
        end else if (cp_mem_rd_en) begin
            mem_rd_en       = 1'b1;
            mem_rd_addr     = cp_mem_rd_addr;
            cp_mem_rd_ready = mem_rd_ready;
        end else if (fx_mem_rd_en) begin
            mem_rd_en       = 1'b1;
            mem_rd_addr     = fx_mem_rd_addr;
            fx_mem_rd_ready = mem_rd_ready;
        end
    end

    always_comb begin
        sc_mem_rd_valid = 1'b0;
        cp_mem_rd_valid = 1'b0;
        fx_mem_rd_valid = 1'b0;
        sc_mem_rd_data  = mem_rd_data;
        cp_mem_rd_data  = mem_rd_data;
        fx_mem_rd_data  = mem_rd_data;

        case (rd_grant_r)
            RD_GRANT_SC: sc_mem_rd_valid = mem_rd_valid;
            RD_GRANT_CP: cp_mem_rd_valid = mem_rd_valid;
            RD_GRANT_FX: fx_mem_rd_valid = mem_rd_valid;
            default: ;
        endcase
    end

    // ---------------------------------------------------------------
    // Write arbiter — copier > fixup (mutually exclusive in practice)
    // ---------------------------------------------------------------
    always_comb begin
        mem_wr_en         = 1'b0;
        mem_wr_addr       = '0;
        mem_wr_data       = '0;
        mem_wr_burst_len  = 4'd1;
        mem_wr_burst_beat = 3'd0;
        mem_wr_burst_last = 1'b1;
        cp_mem_wr_ready   = 1'b0;
        fx_mem_wr_ready   = 1'b0;

        if (cp_mem_wr_en) begin
            mem_wr_en         = 1'b1;
            mem_wr_addr       = cp_mem_wr_addr;
            mem_wr_data       = cp_mem_wr_data;
            mem_wr_burst_len  = cp_mem_wr_burst_len;
            mem_wr_burst_beat = cp_mem_wr_burst_beat;
            mem_wr_burst_last = cp_mem_wr_burst_last;
            cp_mem_wr_ready   = mem_wr_ready;
        end else if (fx_mem_wr_en) begin
            mem_wr_en         = 1'b1;
            mem_wr_addr       = fx_mem_wr_addr;
            mem_wr_data       = fx_mem_wr_data;
            mem_wr_burst_len  = 4'd1;
            mem_wr_burst_beat = 3'd0;
            mem_wr_burst_last = 1'b1;
            fx_mem_wr_ready   = mem_wr_ready;
        end
    end

    assign cp_mem_wr_ack = cp_busy && mem_wr_ack;
    assign fx_mem_wr_ack = fx_busy && mem_wr_ack;

    // ---------------------------------------------------------------
    // Engine instances
    // ---------------------------------------------------------------
    lm1_gc_scanner u_scanner (
        .clk          (clk),
        .rst_n        (rst_n),
        .cmd_valid    (sc_cmd_valid),
        .cmd_ready    (sc_cmd_ready),
        .cmd_base     (cmd_arg0),
        .cmd_size     (cmd_arg1),
        .mem_rd_en    (sc_mem_rd_en),
        .mem_rd_addr  (sc_mem_rd_addr),
        .mem_rd_ready (sc_mem_rd_ready),
        .mem_rd_data  (sc_mem_rd_data),
        .mem_rd_valid (sc_mem_rd_valid),
        .res_valid    (scan_res_valid),
        .res_obj_addr (scan_res_obj),
        .res_field    (scan_res_field),
        .res_ref      (scan_res_ref),
        .res_ready    (scan_res_ready),
        .busy         (sc_busy)
    );

    lm1_gc_copier u_copier (
        .clk               (clk),
        .rst_n             (rst_n),
        .cmd_valid         (cp_cmd_valid),
        .cmd_ready         (cp_cmd_ready),
        .cmd_src_base      (cmd_arg0),
        .cmd_dst_base      (cmd_arg1),
        .cmd_size          (cmd_arg2),
        .shared_base       (shared_base),
        .shared_limit      (shared_limit),
        .mem_rd_en         (cp_mem_rd_en),
        .mem_rd_addr       (cp_mem_rd_addr),
        .mem_rd_ready      (cp_mem_rd_ready),
        .mem_rd_data       (cp_mem_rd_data),
        .mem_rd_valid      (cp_mem_rd_valid),
        .mem_wr_en         (cp_mem_wr_en),
        .mem_wr_addr       (cp_mem_wr_addr),
        .mem_wr_data       (cp_mem_wr_data),
        .mem_wr_burst_len  (cp_mem_wr_burst_len),
        .mem_wr_burst_beat (cp_mem_wr_burst_beat),
        .mem_wr_burst_last (cp_mem_wr_burst_last),
        .mem_wr_ready      (cp_mem_wr_ready),
        .mem_wr_ack        (cp_mem_wr_ack),
        .busy              (cp_busy),
        .dst_ptr           (copy_dst_ptr)
    );

    lm1_gc_fixup u_fixup (
        .clk              (clk),
        .rst_n            (rst_n),
        .cmd_valid        (fx_cmd_valid),
        .cmd_ready        (fx_cmd_ready),
        .cmd_region_base  (cmd_arg0),
        .cmd_region_size  (cmd_arg1),
        .fwd_region_base  (eff_fwd_base),
        .fwd_region_end   (eff_fwd_end),
        .shared_base      (shared_base),
        .shared_limit     (shared_limit),
        .mem_rd_en        (fx_mem_rd_en),
        .mem_rd_addr      (fx_mem_rd_addr),
        .mem_rd_ready     (fx_mem_rd_ready),
        .mem_rd_data      (fx_mem_rd_data),
        .mem_rd_valid     (fx_mem_rd_valid),
        .mem_wr_en        (fx_mem_wr_en),
        .mem_wr_addr      (fx_mem_wr_addr),
        .mem_wr_data      (fx_mem_wr_data),
        .mem_wr_ready     (fx_mem_wr_ready),
        .mem_wr_ack       (fx_mem_wr_ack),
        .busy             (fx_busy)
    );

endmodule
