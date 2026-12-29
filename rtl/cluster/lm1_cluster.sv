// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Cluster Top Module (Revision 0.2 — T3 + M2 Production Defaults)
//
// Instantiates:
//   - TILES_PER_CLUSTER tiles (default 8, each with DOP core, 512 KiB SRAM,
//     4×512 hardware message queues, perf counters)
//   - Intra-cluster + inter-cluster remote message queue router (with direct
//     Tile 0 Q0/Q1 external doorbell hooks for lm1_link)
//   - Non-blocking cluster crossbar ordering local tiles + inbound NoC
//     requests into Port A of the dual-port cluster shared SRAM
//   - Cluster shared SRAM (default 8 MiB = 1M × 64-bit words, dual-port)
//   - Revision 0.2 GC movement engines (scanner + copier + fixup) sharing
//     Port B of cluster SRAM (local addresses) and the NoC VC1 master port
//     with 64-byte (8-word) bursts (remote addresses)
//   - DMA / host-link memory write port into shared SRAM (accepts both
//     cluster-local offsets and global 48-bit cluster SRAM addresses)
//   - Typed 3-VC NoC master/slave memory + inter-cluster RMQ interfaces
//
// Parameters:
//   CLUSTER_ID        — unique cluster ID within the SoC (0 or 1)
//   NUM_CLUSTERS      — total clusters in the SoC (1 standalone, 2 Leviathan)
//   TILES_PER_CLUSTER — tiles per cluster (default 8 = T3 + M2)
//   TILE_MEM_LOG2     — per-tile SRAM size (log2 words, default 16 = 512 KiB)
//   CLUSTER_MEM_LOG2  — cluster shared SRAM (log2 words, default 20 = 8 MiB)
//   XBAR_LATENCY      — cycles from crossbar grant to answer (default 4)
//   NOC_ENABLE        — 0: standalone cluster (all accesses local);
//                       1: 48-bit disjoint address routing over NoC
// ============================================================================
module lm1_cluster
    import lm1_pkg::*;
#(
    parameter int CLUSTER_ID        = 0,
    parameter int NUM_CLUSTERS      = 1,
    parameter int TILES_PER_CLUSTER = 8,
    parameter int TILE_MEM_LOG2     = 16,   // 64K words = 512 KiB per tile
    parameter int CLUSTER_MEM_LOG2  = 20,   // 1M words  = 8 MiB shared
    parameter int XBAR_LATENCY      = 4,
    parameter bit NOC_ENABLE        = 1'b0,
    parameter int NOC_TAG_W         = 8
)
(
    input  logic               clk,
    input  logic               rst_n,

    // --- Per-tile status ---
    output logic [TILES_PER_CLUSTER-1:0] tile_halted,

    // --- Per-tile external memory port (initial program load) ---
    input  logic [TILES_PER_CLUSTER-1:0] ext_mem_en,
    input  logic [TILES_PER_CLUSTER-1:0] ext_mem_we,
    input  logic [TILE_MEM_LOG2-1:0]     ext_mem_addr  [0:TILES_PER_CLUSTER-1],
    input  logic [XLEN-1:0]             ext_mem_wdata [0:TILES_PER_CLUSTER-1],
    output logic [XLEN-1:0]             ext_mem_rdata [0:TILES_PER_CLUSTER-1],

    // --- Per-tile debug ---
    input  logic [REG_IDX_W-1:0]        dbg_reg_addr  [0:TILES_PER_CLUSTER-1],
    output logic [XLEN-1:0]             dbg_reg_data  [0:TILES_PER_CLUSTER-1],

    // --- Shared-heap range for GC movement engines (Rule 3) ---
    input  logic [XLEN-1:0]             cfg_shared_base,
    input  logic [XLEN-1:0]             cfg_shared_limit,

    // --- Outbound NoC memory/atomic master port (tiles VC0 + GC engines VC1) ---
    output logic                         noc_m_req_valid,
    input  logic                         noc_m_req_ready,
    output logic [1:0]                   noc_m_req_vc,
    output mem_op_t                      noc_m_req_op,
    output logic [XLEN-1:0]             noc_m_req_addr,
    output logic [XLEN-1:0]             noc_m_req_wdata,
    output logic [XLEN-1:0]             noc_m_req_cmp,
    output logic [XLEN/8-1:0]           noc_m_req_be,
    output logic [3:0]                   noc_m_req_burst_len,
    output logic                         noc_m_req_burst_last,
    output logic [NOC_TAG_W-1:0]        noc_m_req_tag,

    input  logic                         noc_m_resp_valid,
    output logic                         noc_m_resp_ready,
    input  logic [1:0]                   noc_m_resp_vc,
    input  logic [NOC_TAG_W-1:0]        noc_m_resp_tag,
    input  logic [XLEN-1:0]             noc_m_resp_data,
    input  logic                         noc_m_resp_last,
    input  logic                         noc_m_resp_err,

    // --- Inbound NoC memory/atomic slave port (remote access to this cluster's SRAM) ---
    input  logic                         noc_s_req_valid,
    output logic                         noc_s_req_ready,
    input  logic [1:0]                   noc_s_req_src_ep,
    input  logic [1:0]                   noc_s_req_vc,
    input  mem_op_t                      noc_s_req_op,
    input  logic [XLEN-1:0]             noc_s_req_addr,
    input  logic [XLEN-1:0]             noc_s_req_wdata,
    input  logic [XLEN-1:0]             noc_s_req_cmp,
    input  logic [XLEN/8-1:0]           noc_s_req_be,
    input  logic [3:0]                   noc_s_req_burst_len,
    input  logic                         noc_s_req_burst_last,
    input  logic [NOC_TAG_W-1:0]        noc_s_req_tag,

    output logic                         noc_s_resp_valid,
    input  logic                         noc_s_resp_ready,
    output logic [1:0]                   noc_s_resp_dst_ep,
    output logic [1:0]                   noc_s_resp_vc,
    output logic [NOC_TAG_W-1:0]        noc_s_resp_tag,
    output logic [XLEN-1:0]             noc_s_resp_data,
    output logic                         noc_s_resp_last,
    output logic                         noc_s_resp_err,

    // --- Inter-cluster remote message queue (RMQ) ports ---
    output logic                         noc_rmq_tx_valid,
    input  logic                         noc_rmq_tx_ready,
    output logic [1:0]                   noc_rmq_tx_vc,
    output logic                         noc_rmq_tx_write,
    output logic [XLEN-1:0]             noc_rmq_tx_tile,
    output logic [1:0]                   noc_rmq_tx_queue,
    output logic [XLEN-1:0]             noc_rmq_tx_wdata,
    output logic [NOC_TAG_W-1:0]        noc_rmq_tx_tag,

    input  logic                         noc_rmq_ack_rx_valid,
    output logic                         noc_rmq_ack_rx_ready,
    input  logic                         noc_rmq_ack_rx_ok,
    input  logic                         noc_rmq_ack_rx_noroute,
    input  logic [XLEN-1:0]             noc_rmq_ack_rx_rdata,
    input  logic [NOC_TAG_W-1:0]        noc_rmq_ack_rx_tag,

    input  logic                         noc_rmq_rx_valid,
    output logic                         noc_rmq_rx_ready,
    input  logic [1:0]                   noc_rmq_rx_src_ep,
    input  logic [1:0]                   noc_rmq_rx_vc,
    input  logic                         noc_rmq_rx_write,
    input  logic [XLEN-1:0]             noc_rmq_rx_tile,
    input  logic [1:0]                   noc_rmq_rx_queue,
    input  logic [XLEN-1:0]             noc_rmq_rx_wdata,
    input  logic [NOC_TAG_W-1:0]        noc_rmq_rx_tag,

    output logic                         noc_rmq_ack_tx_valid,
    input  logic                         noc_rmq_ack_tx_ready,
    output logic [1:0]                   noc_rmq_ack_tx_dst_ep,
    output logic                         noc_rmq_ack_tx_ok,
    output logic                         noc_rmq_ack_tx_noroute,
    output logic [XLEN-1:0]             noc_rmq_ack_tx_rdata,
    output logic [NOC_TAG_W-1:0]        noc_rmq_ack_tx_tag,

    // --- Tile 0 Q0/Q1 external doorbell hooks (spec/04-soc.md § 4.4) ---
    input  logic                         ext_t0_q0_wr_en,
    input  logic [XLEN-1:0]             ext_t0_q0_wr_data,
    output logic                         ext_t0_q0_wr_ready,
    input  logic                         ext_t0_q1_rd_en,
    output logic [XLEN-1:0]             ext_t0_q1_rd_data,
    output logic                         ext_t0_q1_rd_valid,

    // --- Memory write port into the shared SRAM (boot + TACC.STORE) ---
    input  logic                         dma_wr_valid,
    output logic                         dma_wr_ready,
    input  logic [XLEN-1:0]             dma_wr_addr,
    input  logic [XLEN-1:0]             dma_wr_data,
    output logic                         dma_wr_error
);

    // ---------------------------------------------------------------
    // Address classification: local cluster shared SRAM vs remote NoC
    // ---------------------------------------------------------------
    localparam logic [XLEN-1:0] CLUSTER_GLOBAL_BASE =
        (CLUSTER_ID == 0) ? ADDR_CL0_SRAM_BASE : ADDR_CL1_SRAM_BASE;
    localparam logic [XLEN-1:0] CLUSTER_GLOBAL_LIMIT =
        (CLUSTER_ID == 0) ? ADDR_CL0_SRAM_LIMIT : ADDR_CL1_SRAM_LIMIT;

    function automatic logic is_local_cluster_addr(logic [XLEN-1:0] byte_addr);
        if (!NOC_ENABLE)
            return 1'b1;
        if (byte_addr >= ADDR_CL_LOCAL_BASE && byte_addr < ADDR_CL_LOCAL_LIMIT)
            return 1'b1;
        if (byte_addr >= CLUSTER_GLOBAL_BASE && byte_addr < CLUSTER_GLOBAL_LIMIT)
            return 1'b1;
        return 1'b0;
    endfunction

    // ---------------------------------------------------------------
    // Per-tile wires
    // ---------------------------------------------------------------
    logic [TILES_PER_CLUSTER-1:0]     xbar_req_valid;
    mem_op_t                          xbar_req_op    [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 xbar_req_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 xbar_req_wdata [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 xbar_req_cmp   [0:TILES_PER_CLUSTER-1];
    logic [XLEN/8-1:0]               xbar_req_be    [0:TILES_PER_CLUSTER-1];
    logic [THREAD_IDX_W-1:0]         xbar_req_tag   [0:TILES_PER_CLUSTER-1];
    logic [TILES_PER_CLUSTER-1:0]     xbar_req_ready;
    logic [TILES_PER_CLUSTER-1:0]     xbar_resp_valid;
    logic [THREAD_IDX_W-1:0]         xbar_resp_tag  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 xbar_resp_data [0:TILES_PER_CLUSTER-1];

    // Per-tile GC engine command
    logic [TILES_PER_CLUSTER-1:0]     tile_gc_cmd_valid;
    logic [3:0]                       tile_gc_cmd_op    [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 tile_gc_cmd_arg0  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 tile_gc_cmd_arg1  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 tile_gc_cmd_arg2  [0:TILES_PER_CLUSTER-1];
    logic [TILES_PER_CLUSTER-1:0]     tile_gc_cmd_ready;
    logic                             gc_busy;

    // Scanner result FIFO
    logic [TILES_PER_CLUSTER-1:0]     tile_scan_fifo_pop;
    logic                             scan_fifo_pop_any;

    // Remote queue requests from each tile's core, and their answers
    logic [TILES_PER_CLUSTER-1:0]     rmq_req, rmq_write, rmq_ack, rmq_ok, rmq_noroute;
    logic [XLEN-1:0]                 rmq_tile  [0:TILES_PER_CLUSTER-1];
    logic [1:0]                       rmq_queue [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 rmq_wdata [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 rmq_rdata [0:TILES_PER_CLUSTER-1];

    // Each tile's queues seen from outside
    logic [TILES_PER_CLUSTER-1:0]     qx_wr_en, qx_wr_ready, qx_rd_en, qx_rd_valid;
    logic [1:0]                       qx_wr_id   [0:TILES_PER_CLUSTER-1];
    logic [1:0]                       qx_rd_id   [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 qx_wr_data [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]                 qx_rd_data [0:TILES_PER_CLUSTER-1];
    logic [3:0]                       tile_mq_empty [0:TILES_PER_CLUSTER-1];
    logic [3:0]                       tile_mq_full  [0:TILES_PER_CLUSTER-1];

    // ---------------------------------------------------------------
    // Tile instances
    // ---------------------------------------------------------------
    genvar t;
    generate
        for (t = 0; t < TILES_PER_CLUSTER; t++) begin : gen_tiles
            lm1_tile #(
                .TILE_MEM_LOG2 (TILE_MEM_LOG2),
                .TILE_ID       (CLUSTER_ID * TILES_PER_CLUSTER + t)
            ) u_tile (
                .clk            (clk),
                .rst_n          (rst_n),
                .halted         (tile_halted[t]),
                .pc_out         (),
                .cycle_count    (),
                // External memory
                .ext_mem_en     (ext_mem_en[t]),
                .ext_mem_we     (ext_mem_we[t]),
                .ext_mem_addr   (ext_mem_addr[t]),
                .ext_mem_wdata  (ext_mem_wdata[t]),
                .ext_mem_rdata  (ext_mem_rdata[t]),
                // Debug
                .dbg_reg_addr   (dbg_reg_addr[t]),
                .dbg_reg_data   (dbg_reg_data[t]),
                // Crossbar / NoC
                .xbar_req_valid (xbar_req_valid[t]),
                .xbar_req_op    (xbar_req_op[t]),
                .xbar_req_addr  (xbar_req_addr[t]),
                .xbar_req_wdata (xbar_req_wdata[t]),
                .xbar_req_cmp   (xbar_req_cmp[t]),
                .xbar_req_be    (xbar_req_be[t]),
                .xbar_req_tag   (xbar_req_tag[t]),
                .xbar_req_ready (xbar_req_ready[t]),
                .xbar_resp_valid(xbar_resp_valid[t]),
                .xbar_resp_tag  (xbar_resp_tag[t]),
                .xbar_resp_data (xbar_resp_data[t]),
                // GC engine command
                .gc_cmd_valid   (tile_gc_cmd_valid[t]),
                .gc_cmd_op      (tile_gc_cmd_op[t]),
                .gc_cmd_arg0    (tile_gc_cmd_arg0[t]),
                .gc_cmd_arg1    (tile_gc_cmd_arg1[t]),
                .gc_cmd_arg2    (tile_gc_cmd_arg2[t]),
                .gc_cmd_ready   (tile_gc_cmd_ready[t]),
                .gc_engine_busy (gc_busy),
                // Scanner result FIFO (shared, broadcast to all tiles)
                .scan_fifo_count     (scan_fifo_count),
                .scan_fifo_head_obj  (scan_fifo_head_obj),
                .scan_fifo_head_field(scan_fifo_head_field),
                .scan_fifo_head_ref  (scan_fifo_head_ref),
                .scan_fifo_pop       (tile_scan_fifo_pop[t]),
                // External queue ports
                .noc_mq_wr_en   (qx_wr_en[t]),
                .noc_mq_wr_id   (qx_wr_id[t]),
                .noc_mq_wr_data (qx_wr_data[t]),
                .noc_mq_wr_ready(qx_wr_ready[t]),
                .noc_mq_rd_en   (qx_rd_en[t]),
                .noc_mq_rd_id   (qx_rd_id[t]),
                .noc_mq_rd_data (qx_rd_data[t]),
                .noc_mq_rd_valid(qx_rd_valid[t]),
                // Queue status
                .mq_empty       (tile_mq_empty[t]),
                .mq_full        (tile_mq_full[t]),
                // Remote queue port
                .rmq_req        (rmq_req[t]),
                .rmq_write      (rmq_write[t]),
                .rmq_tile       (rmq_tile[t]),
                .rmq_queue      (rmq_queue[t]),
                .rmq_wdata      (rmq_wdata[t]),
                .rmq_ack        (rmq_ack[t]),
                .rmq_ok         (rmq_ok[t]),
                .rmq_noroute    (rmq_noroute[t]),
                .rmq_rdata      (rmq_rdata[t])
            );
        end
    endgenerate

    // ---------------------------------------------------------------
    // Message Router (Intra-Cluster + Inter-Cluster NoC RMQ + Doorbells)
    // ---------------------------------------------------------------
    localparam logic [XLEN-1:0] FIRST_TILE  = XLEN'(CLUSTER_ID * TILES_PER_CLUSTER);
    localparam logic [XLEN-1:0] TILE_COUNT  = XLEN'(TILES_PER_CLUSTER);
    localparam logic [XLEN-1:0] TOTAL_TILES = XLEN'(NUM_CLUSTERS * TILES_PER_CLUSTER);

    logic [7:0] wr_first [0:TILES_PER_CLUSTER-1];
    logic [7:0] rd_first [0:TILES_PER_CLUSTER-1];
    logic [TILES_PER_CLUSTER-1:0] wr_granted, rd_granted;
    logic [7:0] wr_sel [0:TILES_PER_CLUSTER-1];
    logic [7:0] rd_sel [0:TILES_PER_CLUSTER-1];

    // Tile 0 external doorbell hooks (spec/04-soc.md § 4.4)
    assign ext_t0_q0_wr_ready = rst_n && !tile_mq_full[0][0];
    assign ext_t0_q1_rd_valid = rst_n && !tile_mq_empty[0][1];
    assign ext_t0_q1_rd_data  = qx_rd_data[0];

    wire t0_db_wr_take = ext_t0_q0_wr_en && ext_t0_q0_wr_ready;
    wire t0_db_rd_take = ext_t0_q1_rd_en && ext_t0_q1_rd_valid;

    function automatic logic in_cluster(logic [XLEN-1:0] tile);
        return (tile - FIRST_TILE) < TILE_COUNT;
    endfunction

    function automatic logic in_other_cluster(logic [XLEN-1:0] tile);
        return NOC_ENABLE && !in_cluster(tile) && (tile < TOTAL_TILES);
    endfunction

    // Inbound NoC RMQ response register (1 cycle latency back to peer cluster)
    logic                 inb_rmq_ack_valid;
    logic [1:0]           inb_rmq_ack_dst_ep;
    logic                 inb_rmq_ack_ok;
    logic                 inb_rmq_ack_noroute;
    logic [XLEN-1:0]     inb_rmq_ack_rdata;
    logic [NOC_TAG_W-1:0] inb_rmq_ack_tag;

    logic                 inb_rmq_wr_take;
    logic                 inb_rmq_rd_take;
    logic [7:0]           inb_rmq_local_g;
    logic                 inb_rmq_bad_tile;

    always_comb begin
        inb_rmq_local_g  = 8'(noc_rmq_rx_tile - FIRST_TILE);
        inb_rmq_bad_tile = !in_cluster(noc_rmq_rx_tile);
        inb_rmq_wr_take  = 1'b0;
        inb_rmq_rd_take  = 1'b0;
        noc_rmq_rx_ready = 1'b0;

        if (NOC_ENABLE && noc_rmq_rx_valid && !inb_rmq_ack_valid) begin
            if (inb_rmq_bad_tile) begin
                noc_rmq_rx_ready = 1'b1;
            end else if (noc_rmq_rx_write) begin
                if (!(inb_rmq_local_g == 8'd0 && t0_db_wr_take)) begin
                    inb_rmq_wr_take  = 1'b1;
                    noc_rmq_rx_ready = 1'b1;
                end
            end else begin
                if (!(inb_rmq_local_g == 8'd0 && t0_db_rd_take)) begin
                    inb_rmq_rd_take  = 1'b1;
                    noc_rmq_rx_ready = 1'b1;
                end
            end
        end
    end

    // Outbound NoC RMQ FSM (local tile -> peer cluster)
    logic                 rmq_out_busy;
    logic [7:0]           rmq_out_owner;
    logic [7:0]           rmq_out_rr;
    logic                 rmq_out_cand_valid;
    logic [7:0]           rmq_out_cand;

    always_comb begin
        int r;
        r = 0;
        rmq_out_cand_valid = 1'b0;
        rmq_out_cand       = 8'd0;
        if (NOC_ENABLE && !rmq_out_busy) begin
            for (int k = 0; k < TILES_PER_CLUSTER; k++) begin
                r = (int'(rmq_out_rr) + k) % TILES_PER_CLUSTER;
                if (!rmq_out_cand_valid && rmq_req[r] && in_other_cluster(rmq_tile[r])) begin
                    rmq_out_cand_valid = 1'b1;
                    rmq_out_cand       = 8'(r);
                end
            end
        end
    end

    assign noc_rmq_tx_valid = rmq_out_cand_valid;
    assign noc_rmq_tx_vc    = (rmq_queue[rmq_out_cand] == QUEUE_GC) ? NOC_VC_GC : NOC_VC_MUTATOR;
    assign noc_rmq_tx_write = rmq_write[rmq_out_cand];
    assign noc_rmq_tx_tile  = rmq_tile[rmq_out_cand];
    assign noc_rmq_tx_queue = rmq_queue[rmq_out_cand];
    assign noc_rmq_tx_wdata = rmq_wdata[rmq_out_cand];
    assign noc_rmq_tx_tag   = NOC_TAG_W'(rmq_out_cand);

    assign noc_rmq_ack_rx_ready   = rmq_out_busy;
    assign noc_rmq_ack_tx_valid   = inb_rmq_ack_valid;
    assign noc_rmq_ack_tx_dst_ep  = inb_rmq_ack_dst_ep;
    assign noc_rmq_ack_tx_ok      = inb_rmq_ack_ok;
    assign noc_rmq_ack_tx_noroute = inb_rmq_ack_noroute;
    assign noc_rmq_ack_tx_rdata   = inb_rmq_ack_rdata;
    assign noc_rmq_ack_tx_tag     = inb_rmq_ack_tag;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rmq_out_busy        <= 1'b0;
            rmq_out_owner       <= 8'd0;
            rmq_out_rr          <= 8'd0;
            inb_rmq_ack_valid   <= 1'b0;
            inb_rmq_ack_dst_ep  <= 2'd0;
            inb_rmq_ack_ok      <= 1'b0;
            inb_rmq_ack_noroute <= 1'b0;
            inb_rmq_ack_rdata   <= '0;
            inb_rmq_ack_tag     <= '0;
        end else begin
            // Outbound RMQ state
            if (!rmq_out_busy) begin
                if (noc_rmq_tx_valid && noc_rmq_tx_ready) begin
                    rmq_out_busy  <= 1'b1;
                    rmq_out_owner <= rmq_out_cand;
                    rmq_out_rr    <= 8'((int'(rmq_out_cand) + 1) % TILES_PER_CLUSTER);
                end
            end else if (noc_rmq_ack_rx_valid && noc_rmq_ack_rx_ready) begin
                rmq_out_busy <= 1'b0;
            end

            // Inbound RMQ ack register
            if (inb_rmq_ack_valid && noc_rmq_ack_tx_ready) begin
                inb_rmq_ack_valid <= 1'b0;
            end
            if (noc_rmq_rx_valid && noc_rmq_rx_ready) begin
                inb_rmq_ack_valid   <= 1'b1;
                inb_rmq_ack_dst_ep  <= noc_rmq_rx_src_ep;
                inb_rmq_ack_tag     <= noc_rmq_rx_tag;
                if (inb_rmq_bad_tile) begin
                    inb_rmq_ack_ok      <= 1'b0;
                    inb_rmq_ack_noroute <= 1'b1;
                    inb_rmq_ack_rdata   <= '0;
                end else if (noc_rmq_rx_write) begin
                    inb_rmq_ack_ok      <= qx_wr_ready[inb_rmq_local_g];
                    inb_rmq_ack_noroute <= 1'b0;
                    inb_rmq_ack_rdata   <= '0;
                end else begin
                    inb_rmq_ack_ok      <= qx_rd_valid[inb_rmq_local_g];
                    inb_rmq_ack_noroute <= 1'b0;
                    inb_rmq_ack_rdata   <= qx_rd_data[inb_rmq_local_g];
                end
            end
        end
    end

    // Grants: each local tile's external queue ports
    // Priority: Tile 0 doorbell hook > Inbound NoC RMQ > Local tiles (RR)
    always_comb begin
        int r;
        r = 0;
        for (int g = 0; g < TILES_PER_CLUSTER; g++) begin
            wr_granted[g] = 1'b0;
            rd_granted[g] = 1'b0;
            wr_sel[g]     = '0;
            rd_sel[g]     = '0;
            qx_wr_en[g]   = 1'b0;
            qx_wr_id[g]   = '0;
            qx_wr_data[g] = '0;
            qx_rd_en[g]   = 1'b0;
            qx_rd_id[g]   = (g == 0) ? QUEUE_WORK_OUT : 2'd0;

            if (g == 0 && t0_db_wr_take) begin
                qx_wr_en[0]   = 1'b1;
                qx_wr_id[0]   = QUEUE_WORK_IN;
                qx_wr_data[0] = ext_t0_q0_wr_data;
            end else if (inb_rmq_wr_take && (inb_rmq_local_g == 8'(g))) begin
                qx_wr_en[g]   = 1'b1;
                qx_wr_id[g]   = noc_rmq_rx_queue;
                qx_wr_data[g] = noc_rmq_rx_wdata;
            end else begin
                for (int k = 0; k < TILES_PER_CLUSTER; k++) begin
                    r = (int'(wr_first[g]) + k) % TILES_PER_CLUSTER;
                    if (!wr_granted[g] && rmq_req[r] && rmq_write[r] &&
                        in_cluster(rmq_tile[r]) &&
                        (rmq_tile[r] - FIRST_TILE) == XLEN'(g)) begin
                        wr_granted[g] = 1'b1;
                        wr_sel[g]     = 8'(r);
                    end
                end
                if (wr_granted[g]) begin
                    qx_wr_en[g]   = 1'b1;
                    qx_wr_id[g]   = rmq_queue[wr_sel[g]];
                    qx_wr_data[g] = rmq_wdata[wr_sel[g]];
                end
            end

            if (g == 0 && t0_db_rd_take) begin
                qx_rd_en[0] = 1'b1;
                qx_rd_id[0] = QUEUE_WORK_OUT;
            end else if (inb_rmq_rd_take && (inb_rmq_local_g == 8'(g))) begin
                qx_rd_en[g] = 1'b1;
                qx_rd_id[g] = noc_rmq_rx_queue;
            end else begin
                for (int k = 0; k < TILES_PER_CLUSTER; k++) begin
                    r = (int'(rd_first[g]) + k) % TILES_PER_CLUSTER;
                    if (!rd_granted[g] && rmq_req[r] && !rmq_write[r] &&
                        in_cluster(rmq_tile[r]) &&
                        (rmq_tile[r] - FIRST_TILE) == XLEN'(g)) begin
                        rd_granted[g] = 1'b1;
                        rd_sel[g]     = 8'(r);
                    end
                end
                if (rd_granted[g]) begin
                    qx_rd_en[g] = 1'b1;
                    qx_rd_id[g] = rmq_queue[rd_sel[g]];
                end
            end
        end
    end

    // Answers to local requesting cores
    always_comb begin
        for (int r = 0; r < TILES_PER_CLUSTER; r++) begin
            rmq_ack[r]     = 1'b0;
            rmq_ok[r]      = 1'b0;
            rmq_noroute[r] = 1'b0;
            rmq_rdata[r]   = '0;
            if (rmq_req[r] && !in_cluster(rmq_tile[r]) && !in_other_cluster(rmq_tile[r])) begin
                rmq_ack[r]     = 1'b1;
                rmq_noroute[r] = 1'b1;
            end
        end
        for (int g = 0; g < TILES_PER_CLUSTER; g++) begin
            if (wr_granted[g]) begin
                rmq_ack[wr_sel[g]] = 1'b1;
                rmq_ok[wr_sel[g]]  = qx_wr_ready[g];
            end
            if (rd_granted[g]) begin
                rmq_ack[rd_sel[g]]   = 1'b1;
                rmq_ok[rd_sel[g]]    = qx_rd_valid[g];
                rmq_rdata[rd_sel[g]] = qx_rd_data[g];
            end
        end
        // Cross-cluster RMQ reply
        if (NOC_ENABLE && rmq_out_busy && noc_rmq_ack_rx_valid) begin
            rmq_ack[rmq_out_owner]     = 1'b1;
            rmq_ok[rmq_out_owner]      = noc_rmq_ack_rx_ok;
            rmq_noroute[rmq_out_owner] = noc_rmq_ack_rx_noroute;
            rmq_rdata[rmq_out_owner]   = noc_rmq_ack_rx_rdata;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int g = 0; g < TILES_PER_CLUSTER; g++) begin
                wr_first[g] <= '0;
                rd_first[g] <= '0;
            end
        end else begin
            for (int g = 0; g < TILES_PER_CLUSTER; g++) begin
                if (wr_granted[g])
                    wr_first[g] <= 8'((int'(wr_sel[g]) + 1) % TILES_PER_CLUSTER);
                if (rd_granted[g])
                    rd_first[g] <= 8'((int'(rd_sel[g]) + 1) % TILES_PER_CLUSTER);
            end
        end
    end

    // ---------------------------------------------------------------
    // Cluster Crossbar (Local Tiles + Optional Inbound NoC Slave Port)
    // ---------------------------------------------------------------
    localparam int XBAR_PORTS = NOC_ENABLE ? (TILES_PER_CLUSTER + 1) : TILES_PER_CLUSTER;

    logic [TILES_PER_CLUSTER-1:0] tile_is_remote;
    logic [XBAR_PORTS-1:0]        xb_req_valid;
    mem_op_t                      xb_req_op    [0:XBAR_PORTS-1];
    logic [XLEN-1:0]             xb_req_addr  [0:XBAR_PORTS-1];
    logic [XLEN-1:0]             xb_req_wdata [0:XBAR_PORTS-1];
    logic [XLEN-1:0]             xb_req_cmp   [0:XBAR_PORTS-1];
    logic [XLEN/8-1:0]           xb_req_be    [0:XBAR_PORTS-1];
    logic [THREAD_IDX_W-1:0]     xb_req_tag   [0:XBAR_PORTS-1];
    logic [XBAR_PORTS-1:0]        xb_req_ready;
    logic [XBAR_PORTS-1:0]        xb_resp_valid;
    logic [THREAD_IDX_W-1:0]     xb_resp_tag  [0:XBAR_PORTS-1];
    logic [XLEN-1:0]             xb_resp_data [0:XBAR_PORTS-1];

    logic               csram_en;
    logic               csram_we;
    logic [XLEN/8-1:0]  csram_be;
    logic [XLEN-1:0]   csram_addr;
    logic [XLEN-1:0]   csram_wdata;
    logic [XLEN-1:0]   csram_rdata;

    // Dedicated wires for inbound NoC slave port -> crossbar port TILES_PER_CLUSTER
    logic                    inb_xb_req_valid;
    mem_op_t                 inb_xb_req_op;
    logic [XLEN-1:0]        inb_xb_req_addr;
    logic [XLEN-1:0]        inb_xb_req_wdata;
    logic [XLEN-1:0]        inb_xb_req_cmp;
    logic [XLEN/8-1:0]      inb_xb_req_be;

    // Classify each tile's crossbar request as local vs remote NoC,
    // and attach inbound NoC slave to port TILES_PER_CLUSTER in one process.
    always_comb begin
        logic [XLEN-1:0] baddr;
        baddr = '0;
        for (int i = 0; i < TILES_PER_CLUSTER; i++) begin
            baddr             = {xbar_req_addr[i][XLEN-4:0], 3'b000};
            tile_is_remote[i] = NOC_ENABLE && !is_local_cluster_addr(baddr);
            xb_req_valid[i]   = xbar_req_valid[i] && !tile_is_remote[i];
            xb_req_op[i]      = xbar_req_op[i];
            xb_req_addr[i]    = xbar_req_addr[i];
            xb_req_wdata[i]   = xbar_req_wdata[i];
            xb_req_cmp[i]     = xbar_req_cmp[i];
            xb_req_be[i]      = xbar_req_be[i];
            xb_req_tag[i]     = xbar_req_tag[i];
        end
        if (NOC_ENABLE) begin
            xb_req_valid[XBAR_PORTS-1] = inb_xb_req_valid;
            xb_req_op[XBAR_PORTS-1]    = inb_xb_req_op;
            xb_req_addr[XBAR_PORTS-1]  = inb_xb_req_addr;
            xb_req_wdata[XBAR_PORTS-1] = inb_xb_req_wdata;
            xb_req_cmp[XBAR_PORTS-1]   = inb_xb_req_cmp;
            xb_req_be[XBAR_PORTS-1]    = inb_xb_req_be;
            xb_req_tag[XBAR_PORTS-1]   = '0;
        end
    end

    // Inbound NoC Slave Port -> Crossbar port TILES_PER_CLUSTER (when NOC_ENABLE)
    generate
        if (NOC_ENABLE) begin : g_noc_slave
            localparam int INB_P = TILES_PER_CLUSTER;

            typedef struct packed {
                logic [1:0]           src_ep;
                logic [1:0]           vc;
                logic [NOC_TAG_W-1:0] tag;
                logic                 send_resp;
                logic                 is_last;
            } inb_meta_t;

            typedef struct packed {
                logic [1:0]           dst_ep;
                logic [1:0]           vc;
                logic [NOC_TAG_W-1:0] tag;
                logic [XLEN-1:0]     data;
                logic                 is_last;
            } inb_resp_t;

            inb_meta_t inb_meta_fifo [0:7];
            logic [2:0] inb_meta_wr, inb_meta_rd;
            logic [3:0] inb_meta_cnt;

            inb_resp_t inb_resp_fifo [0:15];
            logic [3:0] inb_resp_wr, inb_resp_rd;
            logic [4:0] inb_resp_cnt;

            // Multi-beat read burst expander state
            logic                 inb_rd_active;
            logic [XLEN-1:0]     inb_rd_addr;
            logic [3:0]           inb_rd_rem;
            logic [1:0]           inb_rd_src_ep;
            logic [1:0]           inb_rd_vc;
            logic [NOC_TAG_W-1:0] inb_rd_tag;

            logic inb_has_room;
            assign inb_has_room = (inb_meta_cnt < 4'd7) &&
                                  (({1'b0, inb_meta_cnt} + inb_resp_cnt) < 5'd14);

            always_comb begin
                inb_xb_req_valid = 1'b0;
                inb_xb_req_op    = MEM_READ;
                inb_xb_req_addr  = '0;
                inb_xb_req_wdata = '0;
                inb_xb_req_cmp   = '0;
                inb_xb_req_be    = 8'hFF;
                noc_s_req_ready  = 1'b0;

                if (inb_rd_active) begin
                    if (inb_has_room) begin
                        inb_xb_req_valid = 1'b1;
                        inb_xb_req_op    = MEM_READ;
                        inb_xb_req_addr  = {3'b0, inb_rd_addr[XLEN-1:3]};
                    end
                end else if (noc_s_req_valid && inb_has_room) begin
                    inb_xb_req_valid = 1'b1;
                    inb_xb_req_op    = noc_s_req_op;
                    inb_xb_req_addr  = {3'b0, noc_s_req_addr[XLEN-1:3]};
                    inb_xb_req_wdata = noc_s_req_wdata;
                    inb_xb_req_cmp   = noc_s_req_cmp;
                    inb_xb_req_be    = noc_s_req_be;
                    noc_s_req_ready  = xb_req_ready[INB_P];
                end
            end

            wire inb_xb_fire  = xb_req_valid[INB_P] && xb_req_ready[INB_P];
            wire inb_xb_resp  = xb_resp_valid[INB_P];
            wire inb_resp_pop = noc_s_resp_valid && noc_s_resp_ready;
            wire inb_meta_push_send = inb_rd_active
                                    ? 1'b1
                                    : ((noc_s_req_op != MEM_WRITE) || noc_s_req_burst_last);
            wire inb_meta_push_last = inb_rd_active
                                    ? (inb_rd_rem == 4'd1)
                                    : ((noc_s_req_op == MEM_READ) ? (noc_s_req_burst_len <= 4'd1) : 1'b1);
            wire inb_resp_push      = inb_xb_resp && inb_meta_fifo[inb_meta_rd].send_resp;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    inb_meta_wr   <= '0;
                    inb_meta_rd   <= '0;
                    inb_meta_cnt  <= '0;
                    inb_resp_wr   <= '0;
                    inb_resp_rd   <= '0;
                    inb_resp_cnt  <= '0;
                    inb_rd_active <= 1'b0;
                    inb_rd_addr   <= '0;
                    inb_rd_rem    <= '0;
                    inb_rd_src_ep <= '0;
                    inb_rd_vc     <= '0;
                    inb_rd_tag    <= '0;
                end else begin
                    // Meta FIFO push/pop
                    if (inb_xb_fire) begin
                        inb_meta_fifo[inb_meta_wr] <= '{
                            src_ep:    inb_rd_active ? inb_rd_src_ep : noc_s_req_src_ep,
                            vc:        inb_rd_active ? inb_rd_vc     : noc_s_req_vc,
                            tag:       inb_rd_active ? inb_rd_tag    : noc_s_req_tag,
                            send_resp: inb_meta_push_send,
                            is_last:   inb_meta_push_last
                        };
                        inb_meta_wr <= inb_meta_wr + 3'd1;
                    end
                    if (inb_xb_resp) begin
                        inb_meta_rd <= inb_meta_rd + 3'd1;
                    end
                    inb_meta_cnt <= inb_meta_cnt
                                  + (inb_xb_fire ? 4'd1 : 4'd0)
                                  - (inb_xb_resp ? 4'd1 : 4'd0);

                    // Read burst expansion state
                    if (!inb_rd_active) begin
                        if (inb_xb_fire && (noc_s_req_op == MEM_READ) &&
                            (noc_s_req_burst_len > 4'd1)) begin
                            inb_rd_active <= 1'b1;
                            inb_rd_addr   <= noc_s_req_addr + 64'd8;
                            inb_rd_rem    <= noc_s_req_burst_len - 4'd1;
                            inb_rd_src_ep <= noc_s_req_src_ep;
                            inb_rd_vc     <= noc_s_req_vc;
                            inb_rd_tag    <= noc_s_req_tag;
                        end
                    end else if (inb_xb_fire) begin
                        inb_rd_addr <= inb_rd_addr + 64'd8;
                        inb_rd_rem  <= inb_rd_rem - 4'd1;
                        if (inb_rd_rem == 4'd1)
                            inb_rd_active <= 1'b0;
                    end

                    // Response FIFO push/pop
                    if (inb_resp_push) begin
                        inb_resp_fifo[inb_resp_wr] <= '{
                            dst_ep:  inb_meta_fifo[inb_meta_rd].src_ep,
                            vc:      inb_meta_fifo[inb_meta_rd].vc,
                            tag:     inb_meta_fifo[inb_meta_rd].tag,
                            data:    xb_resp_data[INB_P],
                            is_last: inb_meta_fifo[inb_meta_rd].is_last
                        };
                        inb_resp_wr <= inb_resp_wr + 4'd1;
                    end
                    if (inb_resp_pop) begin
                        inb_resp_rd <= inb_resp_rd + 4'd1;
                    end
                    inb_resp_cnt <= inb_resp_cnt
                                  + (inb_resp_push ? 5'd1 : 5'd0)
                                  - (inb_resp_pop  ? 5'd1 : 5'd0);
                end
            end

            assign noc_s_resp_valid  = (inb_resp_cnt != 5'd0);
            assign noc_s_resp_dst_ep = inb_resp_fifo[inb_resp_rd].dst_ep;
            assign noc_s_resp_vc     = inb_resp_fifo[inb_resp_rd].vc;
            assign noc_s_resp_tag    = inb_resp_fifo[inb_resp_rd].tag;
            assign noc_s_resp_data   = inb_resp_fifo[inb_resp_rd].data;
            assign noc_s_resp_last   = inb_resp_fifo[inb_resp_rd].is_last;
            assign noc_s_resp_err    = 1'b0;
        end else begin : g_no_noc_slave
            assign inb_xb_req_valid  = 1'b0;
            assign inb_xb_req_op     = MEM_READ;
            assign inb_xb_req_addr   = '0;
            assign inb_xb_req_wdata  = '0;
            assign inb_xb_req_cmp    = '0;
            assign inb_xb_req_be     = 8'hFF;
            assign noc_s_req_ready   = 1'b0;
            assign noc_s_resp_valid  = 1'b0;
            assign noc_s_resp_dst_ep = 2'd0;
            assign noc_s_resp_vc     = 2'd0;
            assign noc_s_resp_tag    = '0;
            assign noc_s_resp_data   = '0;
            assign noc_s_resp_last   = 1'b1;
            assign noc_s_resp_err    = 1'b0;
        end
    endgenerate

    lm1_crossbar #(
        .NUM_PORTS (XBAR_PORTS),
        .LATENCY   (XBAR_LATENCY)
    ) u_crossbar (
        .clk        (clk),
        .rst_n      (rst_n),
        .req_valid  (xb_req_valid),
        .req_op     (xb_req_op),
        .req_addr   (xb_req_addr),
        .req_wdata  (xb_req_wdata),
        .req_cmp    (xb_req_cmp),
        .req_be     (xb_req_be),
        .req_tag    (xb_req_tag),
        .req_ready  (xb_req_ready),
        .resp_valid (xb_resp_valid),
        .resp_tag   (xb_resp_tag),
        .resp_data  (xb_resp_data),
        .sram_en    (csram_en),
        .sram_we    (csram_we),
        .sram_be    (csram_be),
        .sram_addr  (csram_addr),
        .sram_wdata (csram_wdata),
        .sram_rdata (csram_rdata)
    );

    // ---------------------------------------------------------------
    // Cluster Shared SRAM — Dual-Port (default 8 MiB = 1M × 64b)
    //
    // Port A: crossbar (local tiles + inbound NoC slave)
    // Port B: local GC movement engine accesses, then host-link dma_wr
    // ---------------------------------------------------------------
    localparam int CLUSTER_MEM_DEPTH = 1 << CLUSTER_MEM_LOG2;
    localparam logic [XLEN-1:0] CLUSTER_MEM_BYTES = XLEN'(CLUSTER_MEM_DEPTH) << 3;

    logic               gc_mem_rd_en;
    logic [XLEN-1:0]   gc_mem_rd_addr;
    logic               gc_mem_rd_ready;
    logic [XLEN-1:0]   gc_mem_rd_data;
    logic               gc_mem_rd_valid;

    logic               gc_mem_wr_en;
    logic [XLEN-1:0]   gc_mem_wr_addr;
    logic [XLEN-1:0]   gc_mem_wr_data;
    logic [3:0]         gc_mem_wr_burst_len;
    logic [2:0]         gc_mem_wr_burst_beat;
    logic               gc_mem_wr_burst_last;
    logic               gc_mem_wr_ready;
    logic               gc_mem_wr_ack;

    logic               gc_rd_is_remote, gc_wr_is_remote;
    logic               gc_local_rd_en, gc_local_wr_en;
    logic [XLEN-1:0]   csram_rdata_b;
    logic               gc_local_rd_valid_r;
    logic               gc_local_wr_ack_r;

    assign gc_rd_is_remote = NOC_ENABLE && !is_local_cluster_addr(gc_mem_rd_addr);
    assign gc_wr_is_remote = NOC_ENABLE && !is_local_cluster_addr(gc_mem_wr_addr);
    assign gc_local_rd_en  = gc_mem_rd_en && !gc_rd_is_remote;
    assign gc_local_wr_en  = gc_mem_wr_en && !gc_wr_is_remote;

    // DMA / boot / TACC.STORE write port: accepts both local offsets (< CLUSTER_MEM_BYTES)
    // and global 48-bit cluster SRAM addresses inside this cluster's aperture.
    logic dma_wr_in_mem;
    logic dma_wr_go;
    assign dma_wr_in_mem = (dma_wr_addr[2:0] == 3'b000) && (
        (dma_wr_addr < CLUSTER_MEM_BYTES) ||
        ((dma_wr_addr >= CLUSTER_GLOBAL_BASE) &&
         (dma_wr_addr < (CLUSTER_GLOBAL_BASE + CLUSTER_MEM_BYTES)))
    );
    assign dma_wr_ready  = !(gc_local_rd_en || gc_local_wr_en);
    assign dma_wr_error  = !dma_wr_in_mem;
    assign dma_wr_go     = dma_wr_valid && dma_wr_ready && dma_wr_in_mem;

    lm1_sram_dp #(
        .DATA_WIDTH (XLEN),
        .DEPTH      (CLUSTER_MEM_DEPTH)
    ) u_cluster_sram (
        .clk   (clk),
        // Port A — crossbar
        .a_en    (csram_en),
        .a_we    (csram_we),
        .a_be    (csram_be),
        .a_addr  (csram_addr[CLUSTER_MEM_LOG2-1:0]),
        .a_wdata (csram_wdata),
        .a_rdata (csram_rdata),
        // Port B — local GC engines, then host-link / boot dma_wr
        .b_en    (gc_local_rd_en | gc_local_wr_en | dma_wr_go),
        .b_we    (gc_local_wr_en | dma_wr_go),
        .b_be    ({(XLEN/8){1'b1}}),
        .b_addr  (gc_local_wr_en ? gc_mem_wr_addr[CLUSTER_MEM_LOG2+2:3]
                : gc_local_rd_en ? gc_mem_rd_addr[CLUSTER_MEM_LOG2+2:3]
                                 : dma_wr_addr[CLUSTER_MEM_LOG2+2:3]),
        .b_wdata (gc_local_wr_en ? gc_mem_wr_data : dma_wr_data),
        .b_rdata (csram_rdata_b)
    );

    // Local 1-cycle SRAM read valid & home write ack (1 ack per completed burst)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gc_local_rd_valid_r <= 1'b0;
            gc_local_wr_ack_r   <= 1'b0;
        end else begin
            gc_local_rd_valid_r <= gc_local_rd_en && !gc_local_wr_en;
            gc_local_wr_ack_r   <= gc_local_wr_en && gc_mem_wr_burst_last;
        end
    end

    // ---------------------------------------------------------------
    // Outbound NoC Master Arbiter (GC engines VC1 + Remote Tiles VC0)
    // ---------------------------------------------------------------
    logic [TILES_PER_CLUSTER-1:0] tile_remote_req_ready;
    logic                         gc_remote_rd_ready, gc_remote_wr_ready;
    logic                         gc_remote_rd_valid, gc_remote_wr_ack;
    logic [XLEN-1:0]             gc_remote_rd_data;

    logic                         outb_gc_burst_lock;
    logic [7:0]                   outb_tile_rr;
    logic [7:0]                   outb_tile_defer;
    logic                         outb_sel_is_gc;
    logic                         outb_sel_gc_wr;
    logic [7:0]                   outb_sel_tile;
    logic                         outb_any_tile;

    wire gc_rem_wr_req = gc_mem_wr_en && gc_wr_is_remote;
    wire gc_rem_rd_req = gc_mem_rd_en && gc_rd_is_remote && !gc_rem_wr_req;
    wire gc_rem_req    = gc_rem_wr_req || gc_rem_rd_req;

    always_comb begin
        int i;
        i = 0;
        outb_any_tile         = 1'b0;
        outb_sel_tile         = 8'd0;
        outb_sel_is_gc        = 1'b0;
        outb_sel_gc_wr        = 1'b0;
        tile_remote_req_ready = '0;
        gc_remote_rd_ready    = 1'b0;
        gc_remote_wr_ready    = 1'b0;

        noc_m_req_valid      = 1'b0;
        noc_m_req_vc         = NOC_VC_MUTATOR;
        noc_m_req_op         = MEM_READ;
        noc_m_req_addr       = '0;
        noc_m_req_wdata      = '0;
        noc_m_req_cmp        = '0;
        noc_m_req_be         = 8'hFF;
        noc_m_req_burst_len  = 4'd1;
        noc_m_req_burst_last = 1'b1;
        noc_m_req_tag        = '0;

        if (NOC_ENABLE) begin
            for (int k = 0; k < TILES_PER_CLUSTER; k++) begin
                i = (int'(outb_tile_rr) + k) % TILES_PER_CLUSTER;
                if (!outb_any_tile && xbar_req_valid[i] && tile_is_remote[i]) begin
                    outb_any_tile = 1'b1;
                    outb_sel_tile = 8'(i);
                end
            end

            if (outb_gc_burst_lock && gc_rem_wr_req) begin
                outb_sel_is_gc = 1'b1;
                outb_sel_gc_wr = 1'b1;
            end else if (outb_any_tile && (outb_tile_defer >= 8'd8)) begin
                // Bounded anti-starvation for VC0 tile traffic
                outb_sel_is_gc = 1'b0;
            end else if (gc_rem_req) begin
                outb_sel_is_gc = 1'b1;
                outb_sel_gc_wr = gc_rem_wr_req;
            end else if (outb_any_tile) begin
                outb_sel_is_gc = 1'b0;
            end

            if (outb_sel_is_gc && gc_rem_req) begin
                noc_m_req_valid      = 1'b1;
                noc_m_req_vc         = NOC_VC_GC;
                noc_m_req_op         = outb_sel_gc_wr ? MEM_WRITE : MEM_READ;
                noc_m_req_addr       = outb_sel_gc_wr ? gc_mem_wr_addr : gc_mem_rd_addr;
                noc_m_req_wdata      = gc_mem_wr_data;
                noc_m_req_cmp        = '0;
                noc_m_req_be         = 8'hFF;
                noc_m_req_burst_len  = outb_sel_gc_wr ? gc_mem_wr_burst_len  : 4'd1;
                noc_m_req_burst_last = outb_sel_gc_wr ? gc_mem_wr_burst_last : 1'b1;
                noc_m_req_tag        = outb_sel_gc_wr ? 8'h81 : 8'h80;
                gc_remote_wr_ready   = outb_sel_gc_wr  && noc_m_req_ready;
                gc_remote_rd_ready   = !outb_sel_gc_wr && noc_m_req_ready;
            end else if (outb_any_tile) begin
                noc_m_req_valid      = 1'b1;
                noc_m_req_vc         = NOC_VC_MUTATOR;
                noc_m_req_op         = xbar_req_op[outb_sel_tile];
                noc_m_req_addr       = {xbar_req_addr[outb_sel_tile][XLEN-4:0], 3'b000};
                noc_m_req_wdata      = xbar_req_wdata[outb_sel_tile];
                noc_m_req_cmp        = xbar_req_cmp[outb_sel_tile];
                noc_m_req_be         = xbar_req_be[outb_sel_tile];
                noc_m_req_burst_len  = 4'd1;
                noc_m_req_burst_last = 1'b1;
                noc_m_req_tag        = {1'b0, outb_sel_tile[4:0], xbar_req_tag[outb_sel_tile]};
                tile_remote_req_ready[outb_sel_tile] = noc_m_req_ready;
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            outb_gc_burst_lock <= 1'b0;
            outb_tile_rr       <= 8'd0;
            outb_tile_defer    <= 8'd0;
        end else if (noc_m_req_valid && noc_m_req_ready) begin
            if (outb_sel_is_gc) begin
                outb_gc_burst_lock <= !noc_m_req_burst_last;
                if (noc_m_req_burst_last && outb_any_tile && outb_tile_defer < 8'hFF)
                    outb_tile_defer <= outb_tile_defer + 8'd1;
            end else begin
                outb_tile_rr    <= 8'((int'(outb_sel_tile) + 1) % TILES_PER_CLUSTER);
                outb_tile_defer <= 8'd0;
            end
        end else if (!outb_any_tile) begin
            outb_tile_defer <= 8'd0;
        end
    end

    // Mux tile ready & responses between local crossbar and NoC master
    always_comb begin
        int rt;
        rt                 = 0;
        noc_m_resp_ready   = 1'b0;
        gc_remote_rd_valid = 1'b0;
        gc_remote_wr_ack   = 1'b0;
        gc_remote_rd_data  = noc_m_resp_data;

        for (int i = 0; i < TILES_PER_CLUSTER; i++) begin
            xbar_req_ready[i]  = tile_is_remote[i] ? tile_remote_req_ready[i] : xb_req_ready[i];
            xbar_resp_valid[i] = xb_resp_valid[i];
            xbar_resp_tag[i]   = xb_resp_tag[i];
            xbar_resp_data[i]  = xb_resp_data[i];
        end

        if (NOC_ENABLE && noc_m_resp_valid) begin
            if (noc_m_resp_tag[NOC_TAG_W-1]) begin
                // GC engine response (bit 0 = write ack vs read data)
                if (noc_m_resp_tag[0]) begin
                    noc_m_resp_ready = !gc_local_wr_ack_r;
                    gc_remote_wr_ack = !gc_local_wr_ack_r;
                end else begin
                    noc_m_resp_ready   = !gc_local_rd_valid_r;
                    gc_remote_rd_valid = !gc_local_rd_valid_r;
                end
            end else begin
                rt = int'(noc_m_resp_tag[6:2]);
                if (rt < TILES_PER_CLUSTER) begin
                    // Local crossbar response has priority if same-cycle collision
                    if (!xb_resp_valid[rt]) begin
                        noc_m_resp_ready    = 1'b1;
                        xbar_resp_valid[rt] = 1'b1;
                        xbar_resp_tag[rt]   = noc_m_resp_tag[1:0];
                        xbar_resp_data[rt]  = noc_m_resp_data;
                    end
                end else begin
                    noc_m_resp_ready = 1'b1;
                end
            end
        end
    end

    // Combine local SRAM Port B and remote NoC VC1 for GC movement engines
    assign gc_mem_rd_ready = gc_rd_is_remote ? gc_remote_rd_ready : !gc_local_wr_en;
    assign gc_mem_rd_valid = gc_local_rd_valid_r | gc_remote_rd_valid;
    assign gc_mem_rd_data  = gc_remote_rd_valid ? gc_remote_rd_data : csram_rdata_b;
    assign gc_mem_wr_ready = gc_wr_is_remote ? gc_remote_wr_ready : 1'b1;
    assign gc_mem_wr_ack   = gc_local_wr_ack_r | gc_remote_wr_ack;

    // ---------------------------------------------------------------
    // GC Command Arbiter — first valid tile wins
    // ---------------------------------------------------------------
    logic               gc_cmd_valid_out;
    logic [3:0]         gc_cmd_op_out;
    logic [XLEN-1:0]   gc_cmd_arg0_out;
    logic [XLEN-1:0]   gc_cmd_arg1_out;
    logic [XLEN-1:0]   gc_cmd_arg2_out;
    logic               gc_cmd_ready_in;

    always_comb begin
        gc_cmd_valid_out  = 1'b0;
        gc_cmd_op_out     = '0;
        gc_cmd_arg0_out   = '0;
        gc_cmd_arg1_out   = '0;
        gc_cmd_arg2_out   = '0;
        tile_gc_cmd_ready = '0;

        for (int i = 0; i < TILES_PER_CLUSTER; i++) begin
            if (tile_gc_cmd_valid[i] && !gc_cmd_valid_out) begin
                gc_cmd_valid_out     = 1'b1;
                gc_cmd_op_out        = tile_gc_cmd_op[i];
                gc_cmd_arg0_out      = tile_gc_cmd_arg0[i];
                gc_cmd_arg1_out      = tile_gc_cmd_arg1[i];
                gc_cmd_arg2_out      = tile_gc_cmd_arg2[i];
                tile_gc_cmd_ready[i] = gc_cmd_ready_in;
            end
        end
    end

    // ---------------------------------------------------------------
    // Scanner Result FIFO (128-deep × 144-bit)
    // ---------------------------------------------------------------
    logic               scan_res_valid;
    logic [XLEN-1:0]   scan_res_obj;
    logic [15:0]        scan_res_field;
    logic [XLEN-1:0]   scan_res_ref;
    logic               scan_res_ready;

    localparam int SCAN_FIFO_DEPTH = 128;
    localparam int SCAN_ENTRY_W    = XLEN + 16 + XLEN;

    logic [SCAN_ENTRY_W-1:0] scan_fifo [0:SCAN_FIFO_DEPTH-1];
    logic [6:0] scan_fifo_wr, scan_fifo_rd;
    logic [7:0] scan_fifo_count;

    logic [XLEN-1:0] scan_fifo_head_obj;
    logic [15:0]     scan_fifo_head_field;
    logic [XLEN-1:0] scan_fifo_head_ref;

    wire [SCAN_ENTRY_W-1:0] scan_fifo_head = scan_fifo[scan_fifo_rd];
    assign scan_fifo_head_obj   = scan_fifo_head[SCAN_ENTRY_W-1 -: XLEN];
    assign scan_fifo_head_field = scan_fifo_head[XLEN+15 : XLEN];
    assign scan_fifo_head_ref   = scan_fifo_head[XLEN-1 : 0];

    assign scan_fifo_pop_any = |tile_scan_fifo_pop;
    assign scan_res_ready    = (scan_fifo_count < SCAN_FIFO_DEPTH[7:0]);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scan_fifo_wr    <= '0;
            scan_fifo_rd    <= '0;
            scan_fifo_count <= '0;
        end else begin
            if (scan_res_valid && scan_res_ready && scan_fifo_pop_any && scan_fifo_count != 8'd0) begin
                scan_fifo[scan_fifo_wr] <= {scan_res_obj, scan_res_field, scan_res_ref};
                scan_fifo_wr <= scan_fifo_wr + 7'd1;
                scan_fifo_rd <= scan_fifo_rd + 7'd1;
            end else if (scan_res_valid && scan_res_ready) begin
                scan_fifo[scan_fifo_wr] <= {scan_res_obj, scan_res_field, scan_res_ref};
                scan_fifo_wr <= scan_fifo_wr + 7'd1;
                scan_fifo_count <= scan_fifo_count + 8'd1;
            end else if (scan_fifo_pop_any && scan_fifo_count != 8'd0) begin
                scan_fifo_rd <= scan_fifo_rd + 7'd1;
                scan_fifo_count <= scan_fifo_count - 8'd1;
            end
        end
    end

    // ---------------------------------------------------------------
    // Revision 0.2 GC Movement Engine Top
    // ---------------------------------------------------------------
    lm1_gc_engine_top u_gc_engines (
        .clk               (clk),
        .rst_n             (rst_n),
        .cmd_valid         (gc_cmd_valid_out),
        .cmd_op            (gc_cmd_op_out),
        .cmd_arg0          (gc_cmd_arg0_out),
        .cmd_arg1          (gc_cmd_arg1_out),
        .cmd_arg2          (gc_cmd_arg2_out),
        .cmd_ready         (gc_cmd_ready_in),
        .busy              (gc_busy),
        .shared_base       (cfg_shared_base),
        .shared_limit      (cfg_shared_limit),
        .cfg_fwd_override  (1'b0),
        .cfg_fwd_base      ('0),
        .cfg_fwd_end       ('0),
        .mem_rd_en         (gc_mem_rd_en),
        .mem_rd_addr       (gc_mem_rd_addr),
        .mem_rd_ready      (gc_mem_rd_ready),
        .mem_rd_data       (gc_mem_rd_data),
        .mem_rd_valid      (gc_mem_rd_valid),
        .mem_wr_en         (gc_mem_wr_en),
        .mem_wr_addr       (gc_mem_wr_addr),
        .mem_wr_data       (gc_mem_wr_data),
        .mem_wr_burst_len  (gc_mem_wr_burst_len),
        .mem_wr_burst_beat (gc_mem_wr_burst_beat),
        .mem_wr_burst_last (gc_mem_wr_burst_last),
        .mem_wr_ready      (gc_mem_wr_ready),
        .mem_wr_ack        (gc_mem_wr_ack),
        .scan_res_valid    (scan_res_valid),
        .scan_res_obj      (scan_res_obj),
        .scan_res_field    (scan_res_field),
        .scan_res_ref      (scan_res_ref),
        .scan_res_ready    (scan_res_ready),
        .copy_dst_ptr      ()
    );

endmodule
