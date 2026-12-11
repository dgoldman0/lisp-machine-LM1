// ============================================================================
// LM-1 Tile Top Module
//
// Instantiates a single DOP core, tile SRAM, and exposes:
//   - Cluster crossbar port (read/write to cluster shared SRAM)
//   - GC engine command forwarding
//   - NoC router port stub, and the core's port to other tiles' queues
//   - DMA endpoint stub
//
// Memory map (256 KiB tile SRAM, 32K × 64-bit words):
//   0x0000..0xFFFF  — tile SRAM (via CPU internal SRAM)
//   Cluster accesses go through the crossbar port.
//
// Parameters:
//   TILE_MEM_LOG2 — log2(words), default 15 → 32K words → 256 KiB
//   TILE_ID       — unique tile ID within the SoC
// ============================================================================
module lm1_tile
    import lm1_pkg::*;
#(
    parameter int TILE_MEM_LOG2 = 15,     // 32K words = 256 KiB
    parameter int TILE_ID       = 0
)
(
    input  logic               clk,
    input  logic               rst_n,

    // --- Status ---
    output logic               halted,
    output logic [XLEN-1:0]   pc_out,
    output logic [XLEN-1:0]   cycle_count,   // the core's clocks, stopped while gated

    // --- External memory port (for initial program load) ---
    input  logic               ext_mem_en,
    input  logic               ext_mem_we,
    input  logic [TILE_MEM_LOG2-1:0] ext_mem_addr,
    input  logic [XLEN-1:0]   ext_mem_wdata,
    output logic [XLEN-1:0]   ext_mem_rdata,

    // --- Debug ---
    input  logic [REG_IDX_W-1:0] dbg_reg_addr,
    output logic [XLEN-1:0]     dbg_reg_data,

    // --- Cluster crossbar port (tile ↔ cluster shared SRAM) ---
    output logic               xbar_req_valid,
    output mem_op_t            xbar_req_op,
    output logic [XLEN-1:0]   xbar_req_addr,
    output logic [XLEN-1:0]   xbar_req_wdata,
    output logic [XLEN-1:0]   xbar_req_cmp,
    output logic [XLEN/8-1:0] xbar_req_be,
    output logic [THREAD_IDX_W-1:0] xbar_req_tag,
    input  logic               xbar_req_ready,
    input  logic               xbar_resp_valid,
    input  logic [THREAD_IDX_W-1:0] xbar_resp_tag,
    input  logic [XLEN-1:0]   xbar_resp_data,

    // --- GC engine command (forwarded to cluster engine) ---
    output logic               gc_cmd_valid,
    output logic [3:0]         gc_cmd_op,
    output logic [XLEN-1:0]   gc_cmd_arg0,
    output logic [XLEN-1:0]   gc_cmd_arg1,
    output logic [XLEN-1:0]   gc_cmd_arg2,
    input  logic               gc_cmd_ready,
    input  logic               gc_engine_busy,

    // --- Scanner result FIFO (from cluster, for CPU to drain) ---
    input  logic [7:0]         scan_fifo_count,
    input  logic [XLEN-1:0]   scan_fifo_head_obj,
    input  logic [15:0]        scan_fifo_head_field,
    input  logic [XLEN-1:0]   scan_fifo_head_ref,
    output logic               scan_fifo_pop,

    // --- NoC message port (external side of queue) ---
    input  logic               noc_mq_wr_en,
    input  logic [1:0]         noc_mq_wr_id,
    input  logic [XLEN-1:0]   noc_mq_wr_data,
    output logic               noc_mq_wr_ready,
    input  logic               noc_mq_rd_en,
    input  logic [1:0]         noc_mq_rd_id,
    output logic [XLEN-1:0]   noc_mq_rd_data,
    output logic               noc_mq_rd_valid,

    // --- Queue status ---
    output logic [3:0]         mq_empty,
    output logic [3:0]         mq_full,

    // --- Remote queue port: the core's SEND and RECV on another tile ---
    output logic               rmq_req,
    output logic               rmq_write,
    output logic [XLEN-1:0]   rmq_tile,
    output logic [1:0]         rmq_queue,
    output logic [XLEN-1:0]   rmq_wdata,
    input  logic               rmq_ack,
    input  logic               rmq_ok,
    input  logic               rmq_noroute,      // with rmq_ack: no route reaches the tile
    input  logic [XLEN-1:0]   rmq_rdata
);

    // Tile ID as a 64-bit constant
    logic [XLEN-1:0] tile_id_w;
    assign tile_id_w = XLEN'(TILE_ID);

    // Thread ID — single-thread implementation for now
    logic [XLEN-1:0] thread_id_w;
    assign thread_id_w = '0;

    // ---------------------------------------------------------------
    // Clock gating: gate core clock when tile is halted and no
    // external memory or NoC activity
    // ---------------------------------------------------------------
    logic core_clk_en;
    logic gated_clk;

    assign core_clk_en = ~halted | ext_mem_en |
                          noc_mq_wr_en | noc_mq_rd_en;

    lm1_clock_gate u_clk_gate (
        .clk  (clk),
        .en   (core_clk_en),
        .te   (1'b0),        // no scan mode yet
        .gclk (gated_clk)
    );

    // ---------------------------------------------------------------
    // DOP Core
    // ---------------------------------------------------------------
    lm1_cpu #(
        .MEM_DEPTH_LOG2 (TILE_MEM_LOG2)
    ) u_core (
        .clk            (gated_clk),
        .rst_n          (rst_n),
        .cfg_tile_id    (tile_id_w),
        .cfg_thread_id  (thread_id_w),
        .halted         (halted),
        .pc_out         (pc_out),
        .cycle_count    (cycle_count),
        // External memory (program load)
        .ext_mem_en     (ext_mem_en),
        .ext_mem_we     (ext_mem_we),
        .ext_mem_addr   (ext_mem_addr),
        .ext_mem_wdata  (ext_mem_wdata),
        .ext_mem_rdata  (ext_mem_rdata),
        // Debug
        .dbg_reg_addr   (dbg_reg_addr),
        .dbg_reg_data   (dbg_reg_data),
        // GC engine command (pass through to cluster)
        .gc_cmd_valid   (gc_cmd_valid),
        .gc_cmd_op      (gc_cmd_op),
        .gc_cmd_arg0    (gc_cmd_arg0),
        .gc_cmd_arg1    (gc_cmd_arg1),
        .gc_cmd_arg2    (gc_cmd_arg2),
        .gc_cmd_ready   (gc_cmd_ready),
        .gc_engine_busy (gc_engine_busy),
        // Scanner result FIFO (pass through)
        .scan_fifo_count     (scan_fifo_count),
        .scan_fifo_head_obj  (scan_fifo_head_obj),
        .scan_fifo_head_field(scan_fifo_head_field),
        .scan_fifo_head_ref  (scan_fifo_head_ref),
        .scan_fifo_pop       (scan_fifo_pop),
        // External message queue port (NoC ↔ queue)
        .ext_mq_wr_en   (noc_mq_wr_en),
        .ext_mq_wr_id   (noc_mq_wr_id),
        .ext_mq_wr_data (noc_mq_wr_data),
        .ext_mq_wr_ready(noc_mq_wr_ready),
        .ext_mq_rd_en   (noc_mq_rd_en),
        .ext_mq_rd_id   (noc_mq_rd_id),
        .ext_mq_rd_data (noc_mq_rd_data),
        .ext_mq_rd_valid(noc_mq_rd_valid),
        // Queue status
        .mq_empty       (mq_empty),
        .mq_full        (mq_full),
        // Remote queue port
        .rmq_req        (rmq_req),
        .rmq_write      (rmq_write),
        .rmq_tile       (rmq_tile),
        .rmq_queue      (rmq_queue),
        .rmq_wdata      (rmq_wdata),
        .rmq_ack        (rmq_ack),
        .rmq_ok         (rmq_ok),
        .rmq_noroute    (rmq_noroute),
        .rmq_rdata      (rmq_rdata),
        // Cluster crossbar port
        .xbar_req_valid (xbar_req_valid),
        .xbar_req_op    (xbar_req_op),
        .xbar_req_addr  (xbar_req_addr),
        .xbar_req_wdata (xbar_req_wdata),
        .xbar_req_cmp   (xbar_req_cmp),
        .xbar_req_be    (xbar_req_be),
        .xbar_req_tag   (xbar_req_tag),
        .xbar_req_ready (xbar_req_ready),
        .xbar_resp_valid(xbar_resp_valid),
        .xbar_resp_tag  (xbar_resp_tag),
        .xbar_resp_data (xbar_resp_data)
    );

endmodule
