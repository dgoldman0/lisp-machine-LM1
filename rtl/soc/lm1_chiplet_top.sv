// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Leviathan Chiplet Top-Level (Production T3 + M2 Configuration)
//
// Assembles the complete 2-cluster Leviathan chiplet (spec/04-soc.md § 2–10):
//   - Cluster 0 (EP0): 8 tiles × 512 KiB local SRAM, 8 MiB DP shared SRAM,
//                      8-port SC crossbar + inbound NoC port, Rev 0.2 GC
//                      movement engines (64B burst NoC VC1), Tile 0 Q0/Q1
//                      direct MegaPad doorbell attachment
//   - Cluster 1 (EP1): 8 tiles × 512 KiB local SRAM, 8 MiB DP shared SRAM,
//                      8-port SC crossbar + inbound NoC port, Rev 0.2 GC
//                      movement engines (64B burst NoC VC1)
//   - Inter-Cluster NoC (lm1_noc): 4 endpoints (EP0 Cl0, EP1 Cl1, EP2 LPDDR,
//                      EP3 Host Link), 3 VCs (VC0 Mutator, VC1 GC, VC2 Ctrl)
//                      with hard QoS and bounded anti-starvation, plus
//                      inter-cluster remote message queue (RMQ) routing
//   - Private LPDDR4X/5 Port (EP2): 64-byte burst memory/atomic interface
//                      (512 MiB default aperture at 0x0004_0000_0000)
//   - MegaPad Host Link (EP3): lm1_link + lm1_link_boot wired to sideband,
//                      Cluster 0/1 boot & TACC.STORE write ports, Cluster 0
//                      Tile 0 Q0/Q1 doorbells, and outbound host-memory
//                      reads/writes/atomics across 0x0000_0000_0000..FFFF_FFFF
//
// Production T3 + M2 defaults (all parameterizable for compact Verilator sim):
//   NUM_CLUSTERS      = 2
//   TILES_PER_CLUSTER = 8   (16 total tiles, 64 HW threads)
//   TILE_MEM_LOG2     = 16  (512 KiB/tile = 8 MiB total)
//   CLUSTER_MEM_LOG2  = 20  (8 MiB/cluster = 16 MiB total)
//   LPDDR_MEM_LOG2    = 26  (512 MiB private LPDDR4X/5)
// ============================================================================
module lm1_chiplet_top
    import lm1_pkg::*;
#(
    parameter int          NUM_CLUSTERS      = 2,
    parameter int          TILES_PER_CLUSTER = 8,
    parameter int          TILE_MEM_LOG2     = 16,   // 512 KiB per tile
    parameter int          CLUSTER_MEM_LOG2  = 20,   // 8 MiB per cluster
    parameter int          LPDDR_MEM_LOG2    = 26,   // 512 MiB private LPDDR4X/5
    parameter int          XBAR_LATENCY      = 4,
    parameter int          NOC_MAX_DEFER     = 8,
    parameter int          LINK_RANGES       = 2,
    parameter int          NOC_TAG_W         = 8,
    parameter logic [63:0] BOOT_LOAD_BASE    = ADDR_CL0_SRAM_BASE,
    parameter logic [63:0] DEVICE_NAME       = 64'h0000_0000_0031_4D4C // "LM1"
)
(
    input  logic        clk,
    input  logic        por_n,          // power-on reset; sideband's only reset

    // ---------------------------------------------------------------
    // MegaPad Host Link (EP3, contract v1 — matches lm1_link.sv)
    // ---------------------------------------------------------------
    output logic        lk_rq_valid,
    input  logic        lk_rq_ready,
    output logic [63:0] lk_rq_addr,
    output logic [63:0] lk_rq_wdata,
    output logic        lk_rq_wen,
    output logic [1:0]  lk_rq_size,
    output logic [7:0]  lk_rq_len,
    output logic        lk_rq_cancel,
    input  logic        lk_rs_valid,
    output logic        lk_rs_ready,
    input  logic [63:0] lk_rs_rdata,
    input  logic [1:0]  lk_rs_code,
    input  logic        lk_rs_last,

    input  logic         lk_wq_valid,
    output logic         lk_wq_ready,
    input  logic [63:0]  lk_wq_addr,
    input  logic [511:0] lk_wq_data,
    input  logic [7:0]   lk_wq_len,
    input  logic [7:0]   lk_wq_zeros,
    input  logic         lk_wq_cancel,
    output logic         lk_wa_valid,
    input  logic         lk_wa_ready,
    output logic [1:0]   lk_wa_code,

    input  logic        lk_dbt_valid,
    output logic        lk_dbt_ready,
    input  logic [7:0]  lk_dbt_src,
    output logic        lk_dbr_valid,
    input  logic        lk_dbr_ready,
    output logic [7:0]  lk_dbr_dst,

    // Sideband (live in reset on por_n)
    output logic        sb_present,
    input  logic        sb_rst_n,
    input  logic        sb_stop_req,
    output logic        sb_stopped,
    output logic        sb_ready,
    input  logic        sb_id_req,
    input  logic [7:0]  sb_id_index,
    output logic        sb_id_ack,
    output logic [63:0] sb_id_data,
    input  logic [63:0] sb_boot_addr,
    input  logic [63:0] sb_boot_len,
    input  logic [63:0] sb_boot_arg,

    // ---------------------------------------------------------------
    // Private LPDDR4X/5 Controller Interface (NoC EP2, 64B bursts)
    // ---------------------------------------------------------------
    output logic                 lpddr_req_valid,
    input  logic                 lpddr_req_ready,
    output logic [1:0]           lpddr_req_src_ep,
    output logic [1:0]           lpddr_req_vc,
    output mem_op_t              lpddr_req_op,
    output logic [XLEN-1:0]     lpddr_req_addr,
    output logic [XLEN-1:0]     lpddr_req_wdata,
    output logic [XLEN-1:0]     lpddr_req_cmp,
    output logic [XLEN/8-1:0]   lpddr_req_be,
    output logic [3:0]           lpddr_req_burst_len,
    output logic                 lpddr_req_burst_last,
    output logic [NOC_TAG_W-1:0] lpddr_req_tag,

    input  logic                 lpddr_resp_valid,
    output logic                 lpddr_resp_ready,
    input  logic [1:0]           lpddr_resp_dst_ep,
    input  logic [1:0]           lpddr_resp_vc,
    input  logic [NOC_TAG_W-1:0] lpddr_resp_tag,
    input  logic [XLEN-1:0]     lpddr_resp_data,
    input  logic                 lpddr_resp_last,
    input  logic                 lpddr_resp_err,

    // ---------------------------------------------------------------
    // Optional Host / Sideband Control-Plane NoC Master (EP3 -> NoC, VC2)
    // ---------------------------------------------------------------
    input  logic                 ctrl_noc_req_valid,
    output logic                 ctrl_noc_req_ready,
    input  logic [1:0]           ctrl_noc_req_vc,
    input  mem_op_t              ctrl_noc_req_op,
    input  logic [XLEN-1:0]     ctrl_noc_req_addr,
    input  logic [XLEN-1:0]     ctrl_noc_req_wdata,
    input  logic [XLEN-1:0]     ctrl_noc_req_cmp,
    input  logic [XLEN/8-1:0]   ctrl_noc_req_be,
    input  logic [3:0]           ctrl_noc_req_burst_len,
    input  logic                 ctrl_noc_req_burst_last,
    input  logic [NOC_TAG_W-1:0] ctrl_noc_req_tag,

    output logic                 ctrl_noc_resp_valid,
    input  logic                 ctrl_noc_resp_ready,
    output logic [1:0]           ctrl_noc_resp_vc,
    output logic [NOC_TAG_W-1:0] ctrl_noc_resp_tag,
    output logic [XLEN-1:0]     ctrl_noc_resp_data,
    output logic                 ctrl_noc_resp_last,
    output logic                 ctrl_noc_resp_err,

    // ---------------------------------------------------------------
    // Local lifecycle & lend configuration hooks
    // ---------------------------------------------------------------
    output logic        core_rst_n,
    output logic        boot_done,
    output logic        boot_failed,
    output logic        stop_req,
    output logic [63:0] boot_addr,
    output logic [63:0] boot_len,
    output logic [63:0] boot_arg,
    input  logic        runtime_ready,
    input  logic        runtime_stopped,

    input  logic        lend_valid,
    output logic        lend_ready,
    input  logic [7:0]  lend_index,
    input  logic [63:0] lend_base,
    input  logic [63:0] lend_limit,
    input  logic        lend_write,
    output logic [7:0]  lend_ranges,

    // ---------------------------------------------------------------
    // Per-cluster tile status & bringup/debug loader ports
    // ---------------------------------------------------------------
    output logic [TILES_PER_CLUSTER-1:0] c0_tile_halted,
    output logic [TILES_PER_CLUSTER-1:0] c1_tile_halted,

    input  logic [TILES_PER_CLUSTER-1:0] c0_ext_mem_en,
    input  logic [TILES_PER_CLUSTER-1:0] c0_ext_mem_we,
    input  logic [TILE_MEM_LOG2-1:0]     c0_ext_mem_addr  [0:TILES_PER_CLUSTER-1],
    input  logic [XLEN-1:0]             c0_ext_mem_wdata [0:TILES_PER_CLUSTER-1],
    output logic [XLEN-1:0]             c0_ext_mem_rdata [0:TILES_PER_CLUSTER-1],
    input  logic [REG_IDX_W-1:0]        c0_dbg_reg_addr  [0:TILES_PER_CLUSTER-1],
    output logic [XLEN-1:0]             c0_dbg_reg_data  [0:TILES_PER_CLUSTER-1],

    input  logic [TILES_PER_CLUSTER-1:0] c1_ext_mem_en,
    input  logic [TILES_PER_CLUSTER-1:0] c1_ext_mem_we,
    input  logic [TILE_MEM_LOG2-1:0]     c1_ext_mem_addr  [0:TILES_PER_CLUSTER-1],
    input  logic [XLEN-1:0]             c1_ext_mem_wdata [0:TILES_PER_CLUSTER-1],
    output logic [XLEN-1:0]             c1_ext_mem_rdata [0:TILES_PER_CLUSTER-1],
    input  logic [REG_IDX_W-1:0]        c1_dbg_reg_addr  [0:TILES_PER_CLUSTER-1],
    output logic [XLEN-1:0]             c1_dbg_reg_data  [0:TILES_PER_CLUSTER-1]
);

    if (NUM_CLUSTERS != 2) begin : g_bad_clusters
        $error("lm1_chiplet_top: Leviathan T3+M2 requires NUM_CLUSTERS == 2");
    end

    localparam int NUM_EPS = 4;
    localparam logic [XLEN-1:0] CLUSTER_MEM_BYTES = XLEN'(1) << (CLUSTER_MEM_LOG2 + 3);

    // ---------------------------------------------------------------
    // Reset distribution
    //
    // core_rst_n resets NoC, host-link state, and boot loader.
    // Tiles release reset once boot_done asserts (immediately if boot_len==0).
    // ---------------------------------------------------------------
    logic tiles_rst_n;
    assign tiles_rst_n = core_rst_n && boot_done;

    // ---------------------------------------------------------------
    // Host Link + Boot Loader (EP3)
    // ---------------------------------------------------------------
    logic        hm_req_valid, hm_req_ready, hm_req_we, hm_cancel;
    logic [63:0] hm_req_addr, hm_req_wdata;
    logic [1:0]  hm_req_size;
    logic [7:0]  hm_req_len;
    logic        hm_resp_valid, hm_resp_ready, hm_resp_last;
    logic [63:0] hm_resp_data;
    logic [1:0]  hm_resp_code;

    logic        rt_req_valid, rt_req_ready, rt_req_we, rt_cancel;
    logic [63:0] rt_req_addr, rt_req_wdata;
    logic [1:0]  rt_req_size;
    logic [7:0]  rt_req_len;
    logic        rt_resp_valid, rt_resp_ready, rt_resp_last;
    logic [63:0] rt_resp_data;
    logic [1:0]  rt_resp_code;

    logic        lw_valid, lw_ready, lw_error;
    logic [63:0] lw_addr, lw_data;
    logic        mw_valid, mw_ready, mw_error;
    logic [63:0] mw_addr, mw_data;

    logic        dbi_valid, dbi_ready;
    logic [7:0]  dbi_src;
    logic        dbo_valid, dbo_ready;
    logic [7:0]  dbo_dst;

    lm1_link #(
        .DEVICE_NAME (DEVICE_NAME),
        .RANGES      (LINK_RANGES)
    ) u_link (
        .clk             (clk),
        .por_n           (por_n),
        .lk_rq_valid     (lk_rq_valid),
        .lk_rq_ready     (lk_rq_ready),
        .lk_rq_addr      (lk_rq_addr),
        .lk_rq_wdata     (lk_rq_wdata),
        .lk_rq_wen       (lk_rq_wen),
        .lk_rq_size      (lk_rq_size),
        .lk_rq_len       (lk_rq_len),
        .lk_rq_cancel    (lk_rq_cancel),
        .lk_rs_valid     (lk_rs_valid),
        .lk_rs_ready     (lk_rs_ready),
        .lk_rs_rdata     (lk_rs_rdata),
        .lk_rs_code      (lk_rs_code),
        .lk_rs_last      (lk_rs_last),
        .lk_wq_valid     (lk_wq_valid),
        .lk_wq_ready     (lk_wq_ready),
        .lk_wq_addr      (lk_wq_addr),
        .lk_wq_data      (lk_wq_data),
        .lk_wq_len       (lk_wq_len),
        .lk_wq_zeros     (lk_wq_zeros),
        .lk_wq_cancel    (lk_wq_cancel),
        .lk_wa_valid     (lk_wa_valid),
        .lk_wa_ready     (lk_wa_ready),
        .lk_wa_code      (lk_wa_code),
        .lk_dbt_valid    (lk_dbt_valid),
        .lk_dbt_ready    (lk_dbt_ready),
        .lk_dbt_src      (lk_dbt_src),
        .lk_dbr_valid    (lk_dbr_valid),
        .lk_dbr_ready    (lk_dbr_ready),
        .lk_dbr_dst      (lk_dbr_dst),
        .sb_present      (sb_present),
        .sb_rst_n        (sb_rst_n),
        .sb_stop_req     (sb_stop_req),
        .sb_stopped      (sb_stopped),
        .sb_ready        (sb_ready),
        .sb_id_req       (sb_id_req),
        .sb_id_index     (sb_id_index),
        .sb_id_ack       (sb_id_ack),
        .sb_id_data      (sb_id_data),
        .sb_boot_addr    (sb_boot_addr),
        .sb_boot_len     (sb_boot_len),
        .sb_boot_arg     (sb_boot_arg),
        .core_rst_n      (core_rst_n),
        .stop_req        (stop_req),
        .runtime_stopped (runtime_stopped),
        .runtime_ready   (runtime_ready),
        .boot_addr       (boot_addr),
        .boot_len        (boot_len),
        .boot_arg        (boot_arg),
        .hm_req_valid    (hm_req_valid),
        .hm_req_ready    (hm_req_ready),
        .hm_req_addr     (hm_req_addr),
        .hm_req_wdata    (hm_req_wdata),
        .hm_req_we       (hm_req_we),
        .hm_req_size     (hm_req_size),
        .hm_req_len      (hm_req_len),
        .hm_cancel       (hm_cancel),
        .hm_resp_valid   (hm_resp_valid),
        .hm_resp_ready   (hm_resp_ready),
        .hm_resp_data    (hm_resp_data),
        .hm_resp_code    (hm_resp_code),
        .hm_resp_last    (hm_resp_last),
        .lend_valid      (lend_valid),
        .lend_ready      (lend_ready),
        .lend_index      (lend_index),
        .lend_base       (lend_base),
        .lend_limit      (lend_limit),
        .lend_write      (lend_write),
        .lend_ranges     (lend_ranges),
        .mw_valid        (lw_valid),
        .mw_ready        (lw_ready),
        .mw_addr         (lw_addr),
        .mw_data         (lw_data),
        .mw_error        (lw_error),
        .dbi_valid       (dbi_valid),
        .dbi_ready       (dbi_ready),
        .dbi_src         (dbi_src),
        .dbo_valid       (dbo_valid),
        .dbo_ready       (dbo_ready),
        .dbo_dst         (dbo_dst)
    );

    lm1_link_boot #(
        .BURST_WORDS (8),
        .LOAD_BASE   (BOOT_LOAD_BASE)
    ) u_boot (
        .clk           (clk),
        .rst_n         (core_rst_n),
        .boot_addr     (boot_addr),
        .boot_len      (boot_len),
        .hm_req_valid  (hm_req_valid),
        .hm_req_ready  (hm_req_ready),
        .hm_req_addr   (hm_req_addr),
        .hm_req_wdata  (hm_req_wdata),
        .hm_req_we     (hm_req_we),
        .hm_req_size   (hm_req_size),
        .hm_req_len    (hm_req_len),
        .hm_cancel     (hm_cancel),
        .hm_resp_valid (hm_resp_valid),
        .hm_resp_ready (hm_resp_ready),
        .hm_resp_data  (hm_resp_data),
        .hm_resp_code  (hm_resp_code),
        .hm_resp_last  (hm_resp_last),
        .rt_req_valid  (rt_req_valid),
        .rt_req_ready  (rt_req_ready),
        .rt_req_addr   (rt_req_addr),
        .rt_req_wdata  (rt_req_wdata),
        .rt_req_we     (rt_req_we),
        .rt_req_size   (rt_req_size),
        .rt_req_len    (rt_req_len),
        .rt_cancel     (rt_cancel),
        .rt_resp_valid (rt_resp_valid),
        .rt_resp_ready (rt_resp_ready),
        .rt_resp_data  (rt_resp_data),
        .rt_resp_code  (rt_resp_code),
        .rt_resp_last  (rt_resp_last),
        .lw_valid      (lw_valid),
        .lw_ready      (lw_ready),
        .lw_addr       (lw_addr),
        .lw_data       (lw_data),
        .lw_error      (lw_error),
        .mw_valid      (mw_valid),
        .mw_ready      (mw_ready),
        .mw_addr       (mw_addr),
        .mw_data       (mw_data),
        .mw_error      (mw_error),
        .boot_done     (boot_done),
        .boot_failed   (boot_failed)
    );

    // ---------------------------------------------------------------
    // Boot & TACC.STORE Write Router -> Cluster 0 / Cluster 1 Shared SRAM
    // ---------------------------------------------------------------
    logic c0_dma_wr_valid, c0_dma_wr_ready, c0_dma_wr_error;
    logic c1_dma_wr_valid, c1_dma_wr_ready, c1_dma_wr_error;

    wire mw_to_c0 = (mw_addr < CLUSTER_MEM_BYTES) ||
                    (mw_addr >= ADDR_CL0_SRAM_BASE && mw_addr < ADDR_CL0_SRAM_LIMIT);
    wire mw_to_c1 = (mw_addr >= ADDR_CL1_SRAM_BASE && mw_addr < ADDR_CL1_SRAM_LIMIT);

    assign c0_dma_wr_valid = mw_valid && mw_to_c0;
    assign c1_dma_wr_valid = mw_valid && !mw_to_c0 && mw_to_c1;
    assign mw_ready        = mw_to_c0 ? c0_dma_wr_ready
                           : mw_to_c1 ? c1_dma_wr_ready
                                      : 1'b1;
    assign mw_error        = mw_to_c0 ? c0_dma_wr_error
                           : mw_to_c1 ? c1_dma_wr_error
                                      : 1'b1;

    // ---------------------------------------------------------------
    // MegaPad Doorbell Wiring <-> Cluster 0 Tile 0 Q0 (in) & Q1 (out)
    // (spec/04-soc.md § 4.4)
    // ---------------------------------------------------------------
    logic            c0_t0_q0_wr_en, c0_t0_q0_wr_ready;
    logic [XLEN-1:0] c0_t0_q0_wr_data;
    logic            c0_t0_q1_rd_en, c0_t0_q1_rd_valid;
    logic [XLEN-1:0] c0_t0_q1_rd_data;

    // Inbound doorbell -> Cluster 0 Tile 0 Q0 as fixnum(src)
    assign c0_t0_q0_wr_en   = dbi_valid;
    assign c0_t0_q0_wr_data = tag_fixnum({56'd0, dbi_src});
    assign dbi_ready        = c0_t0_q0_wr_ready;

    // Outbound doorbell <- Cluster 0 Tile 0 Q1: fixnum 0..255 rings participant N;
    // non-fixnum or out-of-range words are silently dropped.
    logic       dbo_buf_valid;
    logic [7:0] dbo_buf_dst;

    assign dbo_valid      = dbo_buf_valid;
    assign dbo_dst        = dbo_buf_dst;
    assign c0_t0_q1_rd_en = c0_t0_q1_rd_valid && (!dbo_buf_valid || dbo_ready);

    always_ff @(posedge clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            dbo_buf_valid <= 1'b0;
            dbo_buf_dst   <= 8'd0;
        end else begin
            if (dbo_buf_valid && dbo_ready)
                dbo_buf_valid <= 1'b0;
            if (c0_t0_q1_rd_en) begin
                if (is_fixnum(c0_t0_q1_rd_data) && (c0_t0_q1_rd_data[63:9] == 55'd0)) begin
                    dbo_buf_valid <= 1'b1;
                    dbo_buf_dst   <= c0_t0_q1_rd_data[8:1];
                end
            end
        end
    end

    // ---------------------------------------------------------------
    // 4-Endpoint, 3-VC Hard-QoS NoC Wires
    // ---------------------------------------------------------------
    logic [NUM_EPS-1:0]         noc_m_req_valid, noc_m_req_ready;
    logic [1:0]                 noc_m_req_vc         [0:NUM_EPS-1];
    mem_op_t                    noc_m_req_op         [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_m_req_addr       [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_m_req_wdata      [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_m_req_cmp        [0:NUM_EPS-1];
    logic [XLEN/8-1:0]          noc_m_req_be         [0:NUM_EPS-1];
    logic [3:0]                 noc_m_req_burst_len  [0:NUM_EPS-1];
    logic [NUM_EPS-1:0]         noc_m_req_burst_last;
    logic [NOC_TAG_W-1:0]       noc_m_req_tag        [0:NUM_EPS-1];

    logic [NUM_EPS-1:0]         noc_m_resp_valid, noc_m_resp_ready;
    logic [1:0]                 noc_m_resp_vc        [0:NUM_EPS-1];
    logic [NOC_TAG_W-1:0]       noc_m_resp_tag       [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_m_resp_data      [0:NUM_EPS-1];
    logic [NUM_EPS-1:0]         noc_m_resp_last, noc_m_resp_err;

    logic [NUM_EPS-1:0]         noc_s_req_valid, noc_s_req_ready;
    logic [1:0]                 noc_s_req_src_ep     [0:NUM_EPS-1];
    logic [1:0]                 noc_s_req_vc         [0:NUM_EPS-1];
    mem_op_t                    noc_s_req_op         [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_s_req_addr       [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_s_req_wdata      [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_s_req_cmp        [0:NUM_EPS-1];
    logic [XLEN/8-1:0]          noc_s_req_be         [0:NUM_EPS-1];
    logic [3:0]                 noc_s_req_burst_len  [0:NUM_EPS-1];
    logic [NUM_EPS-1:0]         noc_s_req_burst_last;
    logic [NOC_TAG_W-1:0]       noc_s_req_tag        [0:NUM_EPS-1];

    logic [NUM_EPS-1:0]         noc_s_resp_valid, noc_s_resp_ready;
    logic [1:0]                 noc_s_resp_dst_ep    [0:NUM_EPS-1];
    logic [1:0]                 noc_s_resp_vc        [0:NUM_EPS-1];
    logic [NOC_TAG_W-1:0]       noc_s_resp_tag       [0:NUM_EPS-1];
    logic [XLEN-1:0]            noc_s_resp_data      [0:NUM_EPS-1];
    logic [NUM_EPS-1:0]         noc_s_resp_last, noc_s_resp_err;

    // Inter-cluster RMQ wires
    logic [1:0]                 rmq_tx_valid, rmq_tx_ready, rmq_tx_write;
    logic [1:0]                 rmq_tx_vc        [0:1];
    logic [XLEN-1:0]            rmq_tx_tile      [0:1];
    logic [1:0]                 rmq_tx_queue     [0:1];
    logic [XLEN-1:0]            rmq_tx_wdata     [0:1];
    logic [NOC_TAG_W-1:0]       rmq_tx_tag       [0:1];

    logic [1:0]                 rmq_rx_valid, rmq_rx_ready, rmq_rx_write;
    logic [1:0]                 rmq_rx_src_ep    [0:1];
    logic [1:0]                 rmq_rx_vc        [0:1];
    logic [XLEN-1:0]            rmq_rx_tile      [0:1];
    logic [1:0]                 rmq_rx_queue     [0:1];
    logic [XLEN-1:0]            rmq_rx_wdata     [0:1];
    logic [NOC_TAG_W-1:0]       rmq_rx_tag       [0:1];

    logic [1:0]                 rmq_ack_tx_valid, rmq_ack_tx_ready;
    logic [1:0]                 rmq_ack_tx_dst_ep [0:1];
    logic [1:0]                 rmq_ack_tx_ok, rmq_ack_tx_noroute;
    logic [XLEN-1:0]            rmq_ack_tx_rdata  [0:1];
    logic [NOC_TAG_W-1:0]       rmq_ack_tx_tag    [0:1];

    logic [1:0]                 rmq_ack_rx_valid, rmq_ack_rx_ready;
    logic [1:0]                 rmq_ack_rx_ok, rmq_ack_rx_noroute;
    logic [XLEN-1:0]            rmq_ack_rx_rdata  [0:1];
    logic [NOC_TAG_W-1:0]       rmq_ack_rx_tag    [0:1];

    // EP2 master port unused (LPDDR is a slave target); tie off cleanly
    assign noc_m_req_valid[NOC_EP_LPDDR]      = 1'b0;
    assign noc_m_req_vc[NOC_EP_LPDDR]         = NOC_VC_MUTATOR;
    assign noc_m_req_op[NOC_EP_LPDDR]         = MEM_READ;
    assign noc_m_req_addr[NOC_EP_LPDDR]       = '0;
    assign noc_m_req_wdata[NOC_EP_LPDDR]      = '0;
    assign noc_m_req_cmp[NOC_EP_LPDDR]        = '0;
    assign noc_m_req_be[NOC_EP_LPDDR]         = 8'hFF;
    assign noc_m_req_burst_len[NOC_EP_LPDDR]  = 4'd1;
    assign noc_m_req_burst_last[NOC_EP_LPDDR] = 1'b1;
    assign noc_m_req_tag[NOC_EP_LPDDR]        = '0;
    assign noc_m_resp_ready[NOC_EP_LPDDR]     = 1'b1;

    // EP2 slave port -> external Private LPDDR4X/5 interface
    assign lpddr_req_valid      = noc_s_req_valid[NOC_EP_LPDDR];
    assign noc_s_req_ready[NOC_EP_LPDDR] = lpddr_req_ready;
    assign lpddr_req_src_ep     = noc_s_req_src_ep[NOC_EP_LPDDR];
    assign lpddr_req_vc         = noc_s_req_vc[NOC_EP_LPDDR];
    assign lpddr_req_op         = noc_s_req_op[NOC_EP_LPDDR];
    assign lpddr_req_addr       = noc_s_req_addr[NOC_EP_LPDDR];
    assign lpddr_req_wdata      = noc_s_req_wdata[NOC_EP_LPDDR];
    assign lpddr_req_cmp        = noc_s_req_cmp[NOC_EP_LPDDR];
    assign lpddr_req_be         = noc_s_req_be[NOC_EP_LPDDR];
    assign lpddr_req_burst_len  = noc_s_req_burst_len[NOC_EP_LPDDR];
    assign lpddr_req_burst_last = noc_s_req_burst_last[NOC_EP_LPDDR];
    assign lpddr_req_tag        = noc_s_req_tag[NOC_EP_LPDDR];

    assign noc_s_resp_valid[NOC_EP_LPDDR]  = lpddr_resp_valid;
    assign lpddr_resp_ready                = noc_s_resp_ready[NOC_EP_LPDDR];
    assign noc_s_resp_dst_ep[NOC_EP_LPDDR] = lpddr_resp_dst_ep;
    assign noc_s_resp_vc[NOC_EP_LPDDR]     = lpddr_resp_vc;
    assign noc_s_resp_tag[NOC_EP_LPDDR]    = lpddr_resp_tag;
    assign noc_s_resp_data[NOC_EP_LPDDR]   = lpddr_resp_data;
    assign noc_s_resp_last[NOC_EP_LPDDR]   = lpddr_resp_last;
    assign noc_s_resp_err[NOC_EP_LPDDR]    = lpddr_resp_err;

    // EP3 master port -> optional Host / Sideband Control-Plane VC2 injection
    assign noc_m_req_valid[NOC_EP_LINK]      = ctrl_noc_req_valid;
    assign ctrl_noc_req_ready                = noc_m_req_ready[NOC_EP_LINK];
    assign noc_m_req_vc[NOC_EP_LINK]         = ctrl_noc_req_vc;
    assign noc_m_req_op[NOC_EP_LINK]         = ctrl_noc_req_op;
    assign noc_m_req_addr[NOC_EP_LINK]       = ctrl_noc_req_addr;
    assign noc_m_req_wdata[NOC_EP_LINK]      = ctrl_noc_req_wdata;
    assign noc_m_req_cmp[NOC_EP_LINK]        = ctrl_noc_req_cmp;
    assign noc_m_req_be[NOC_EP_LINK]         = ctrl_noc_req_be;
    assign noc_m_req_burst_len[NOC_EP_LINK]  = ctrl_noc_req_burst_len;
    assign noc_m_req_burst_last[NOC_EP_LINK] = ctrl_noc_req_burst_last;
    assign noc_m_req_tag[NOC_EP_LINK]        = ctrl_noc_req_tag;

    assign ctrl_noc_resp_valid             = noc_m_resp_valid[NOC_EP_LINK];
    assign noc_m_resp_ready[NOC_EP_LINK]   = ctrl_noc_resp_ready;
    assign ctrl_noc_resp_vc                = noc_m_resp_vc[NOC_EP_LINK];
    assign ctrl_noc_resp_tag               = noc_m_resp_tag[NOC_EP_LINK];
    assign ctrl_noc_resp_data              = noc_m_resp_data[NOC_EP_LINK];
    assign ctrl_noc_resp_last              = noc_m_resp_last[NOC_EP_LINK];
    assign ctrl_noc_resp_err               = noc_m_resp_err[NOC_EP_LINK];

    // ---------------------------------------------------------------
    // EP3 Slave Bridge: NoC Slave EP3 <-> lm1_link_boot.rt_* (MegaPad Lent Mem)
    //
    // Handles:
    //   - Single-word & 64-byte burst reads (MEM_READ)
    //   - Full-word, sub-word byte-enabled (STB/STH/STW), & 64-byte burst writes
    //   - Serialized atomic CAS.TAGGED / FAA over MegaPad lent memory
    // ---------------------------------------------------------------
    function automatic void decode_be_to_link(
        input  logic [XLEN-1:0]   base_addr,
        input  logic [XLEN/8-1:0] be,
        input  logic [XLEN-1:0]   wdata,
        output logic [XLEN-1:0]   out_addr,
        output logic [1:0]        out_size,
        output logic [XLEN-1:0]   out_wdata
    );
        out_addr  = base_addr;
        out_size  = 2'd3;
        out_wdata = wdata;
        case (be)
            8'h01: begin out_addr = base_addr + 64'd0; out_size = 2'd0; out_wdata = {56'd0, wdata[7:0]};   end
            8'h02: begin out_addr = base_addr + 64'd1; out_size = 2'd0; out_wdata = {56'd0, wdata[15:8]};  end
            8'h04: begin out_addr = base_addr + 64'd2; out_size = 2'd0; out_wdata = {56'd0, wdata[23:16]}; end
            8'h08: begin out_addr = base_addr + 64'd3; out_size = 2'd0; out_wdata = {56'd0, wdata[31:24]}; end
            8'h10: begin out_addr = base_addr + 64'd4; out_size = 2'd0; out_wdata = {56'd0, wdata[39:32]}; end
            8'h20: begin out_addr = base_addr + 64'd5; out_size = 2'd0; out_wdata = {56'd0, wdata[47:40]}; end
            8'h40: begin out_addr = base_addr + 64'd6; out_size = 2'd0; out_wdata = {56'd0, wdata[55:48]}; end
            8'h80: begin out_addr = base_addr + 64'd7; out_size = 2'd0; out_wdata = {56'd0, wdata[63:56]}; end
            8'h03: begin out_addr = base_addr + 64'd0; out_size = 2'd1; out_wdata = {48'd0, wdata[15:0]};  end
            8'h0C: begin out_addr = base_addr + 64'd2; out_size = 2'd1; out_wdata = {48'd0, wdata[31:16]}; end
            8'h30: begin out_addr = base_addr + 64'd4; out_size = 2'd1; out_wdata = {48'd0, wdata[47:32]}; end
            8'hC0: begin out_addr = base_addr + 64'd6; out_size = 2'd1; out_wdata = {48'd0, wdata[63:48]}; end
            8'h0F: begin out_addr = base_addr + 64'd0; out_size = 2'd2; out_wdata = {32'd0, wdata[31:0]};  end
            8'hF0: begin out_addr = base_addr + 64'd4; out_size = 2'd2; out_wdata = {32'd0, wdata[63:32]}; end
            default: begin out_addr = base_addr;       out_size = 2'd3; out_wdata = wdata;                 end
        endcase
    endfunction

    typedef enum logic [3:0] {
        EP3_IDLE,
        EP3_RD_RESP,
        EP3_WR_DATA,
        EP3_WR_DRAIN,
        EP3_WR_RESP,
        EP3_AT_RD,
        EP3_AT_WR,
        EP3_AT_WR_WAIT,
        EP3_AT_RESP
    } ep3_state_t;

    ep3_state_t           ep3_st;
    logic [1:0]           ep3_src_ep;
    logic [1:0]           ep3_vc;
    logic [NOC_TAG_W-1:0] ep3_tag;
    mem_op_t              ep3_at_op;
    logic [XLEN-1:0]     ep3_at_addr, ep3_at_wdata, ep3_at_cmp, ep3_at_old;
    logic                 ep3_err_lat;

    logic [XLEN-1:0]     ep3_dec_addr, ep3_dec_wdata;
    logic [1:0]           ep3_dec_size;

    // Dedicated scalar/vector bridge wires to avoid multi-driven packed-vector warnings
    logic                 ep3_s_req_ready;
    logic                 ep3_s_resp_valid;
    logic [1:0]           ep3_s_resp_dst_ep;
    logic [1:0]           ep3_s_resp_vc;
    logic [NOC_TAG_W-1:0] ep3_s_resp_tag;
    logic [XLEN-1:0]     ep3_s_resp_data;
    logic                 ep3_s_resp_last;
    logic                 ep3_s_resp_err;

    assign noc_s_req_ready[NOC_EP_LINK]   = ep3_s_req_ready;
    assign noc_s_resp_valid[NOC_EP_LINK]  = ep3_s_resp_valid;
    assign noc_s_resp_dst_ep[NOC_EP_LINK] = ep3_s_resp_dst_ep;
    assign noc_s_resp_vc[NOC_EP_LINK]     = ep3_s_resp_vc;
    assign noc_s_resp_tag[NOC_EP_LINK]    = ep3_s_resp_tag;
    assign noc_s_resp_data[NOC_EP_LINK]   = ep3_s_resp_data;
    assign noc_s_resp_last[NOC_EP_LINK]   = ep3_s_resp_last;
    assign noc_s_resp_err[NOC_EP_LINK]    = ep3_s_resp_err;

    always_comb begin
        logic [7:0] blen_m1;
        blen_m1 = (noc_s_req_burst_len[NOC_EP_LINK] > 4'd0)
                ? {4'd0, noc_s_req_burst_len[NOC_EP_LINK] - 4'd1}
                : 8'd0;

        decode_be_to_link(
            noc_s_req_addr[NOC_EP_LINK],
            (noc_s_req_burst_len[NOC_EP_LINK] > 4'd1) ? 8'hFF : noc_s_req_be[NOC_EP_LINK],
            noc_s_req_wdata[NOC_EP_LINK],
            ep3_dec_addr, ep3_dec_size, ep3_dec_wdata
        );

        ep3_s_req_ready   = 1'b0;
        ep3_s_resp_valid  = 1'b0;
        ep3_s_resp_dst_ep = ep3_src_ep;
        ep3_s_resp_vc     = ep3_vc;
        ep3_s_resp_tag    = ep3_tag;
        ep3_s_resp_data   = '0;
        ep3_s_resp_last   = 1'b1;
        ep3_s_resp_err    = 1'b0;

        rt_req_valid  = 1'b0;
        rt_req_addr   = '0;
        rt_req_wdata  = '0;
        rt_req_we     = 1'b0;
        rt_req_size   = 2'd3;
        rt_req_len    = 8'd0;
        rt_cancel     = 1'b0;
        rt_resp_ready = 1'b0;

        case (ep3_st)
        EP3_IDLE: begin
            if (noc_s_req_valid[NOC_EP_LINK]) begin
                if (noc_s_req_op[NOC_EP_LINK] == MEM_READ) begin
                    rt_req_valid    = 1'b1;
                    rt_req_we       = 1'b0;
                    rt_req_addr     = noc_s_req_addr[NOC_EP_LINK];
                    rt_req_size     = 2'd3;
                    rt_req_len      = blen_m1;
                    ep3_s_req_ready = rt_req_ready;
                end else if (noc_s_req_op[NOC_EP_LINK] == MEM_WRITE) begin
                    rt_req_valid    = 1'b1;
                    rt_req_we       = 1'b1;
                    rt_req_addr     = ep3_dec_addr;
                    rt_req_wdata    = ep3_dec_wdata;
                    rt_req_size     = ep3_dec_size;
                    rt_req_len      = blen_m1;
                    ep3_s_req_ready = rt_req_ready;
                end else begin
                    // MEM_CAS / MEM_FAA: read old 64-bit word first
                    rt_req_valid    = 1'b1;
                    rt_req_we       = 1'b0;
                    rt_req_addr     = noc_s_req_addr[NOC_EP_LINK];
                    rt_req_size     = 2'd3;
                    rt_req_len      = 8'd0;
                    ep3_s_req_ready = rt_req_ready;
                end
            end
        end

        EP3_RD_RESP: begin
            ep3_s_resp_valid = rt_resp_valid;
            ep3_s_resp_data  = rt_resp_data;
            ep3_s_resp_last  = rt_resp_last;
            ep3_s_resp_err   = (rt_resp_code != 2'd0);
            rt_resp_ready    = noc_s_resp_ready[NOC_EP_LINK];
        end

        EP3_WR_DATA: begin
            if (rt_resp_valid) begin
                // Link ended burst early with error; accept response and drain remaining beats
                rt_resp_ready = 1'b1;
            end else if (noc_s_req_valid[NOC_EP_LINK]) begin
                rt_req_valid    = 1'b1;
                rt_req_we       = 1'b1;
                rt_req_wdata    = noc_s_req_wdata[NOC_EP_LINK];
                rt_req_size     = 2'd3;
                ep3_s_req_ready = rt_req_ready;
            end
        end

        EP3_WR_DRAIN: begin
            // Drain leftover burst beats after an early link refusal/error
            ep3_s_req_ready = 1'b1;
        end

        EP3_WR_RESP: begin
            ep3_s_resp_valid = rt_resp_valid;
            ep3_s_resp_data  = '0;
            ep3_s_resp_last  = 1'b1;
            ep3_s_resp_err   = (rt_resp_code != 2'd0);
            rt_resp_ready    = noc_s_resp_ready[NOC_EP_LINK];
        end

        EP3_AT_RD: begin
            rt_resp_ready = 1'b1;
        end

        EP3_AT_WR: begin
            rt_req_valid = 1'b1;
            rt_req_we    = 1'b1;
            rt_req_addr  = ep3_at_addr;
            rt_req_wdata = atomic_value(ep3_at_op, ep3_at_old, ep3_at_wdata);
            rt_req_size  = 2'd3;
            rt_req_len   = 8'd0;
        end

        EP3_AT_WR_WAIT: begin
            rt_resp_ready = 1'b1;
        end

        EP3_AT_RESP: begin
            ep3_s_resp_valid = 1'b1;
            ep3_s_resp_data  = ep3_at_old;
            ep3_s_resp_last  = 1'b1;
            ep3_s_resp_err   = ep3_err_lat;
        end

        default: ;
        endcase
    end

    always_ff @(posedge clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            ep3_st       <= EP3_IDLE;
            ep3_src_ep   <= 2'd0;
            ep3_vc       <= NOC_VC_MUTATOR;
            ep3_tag      <= '0;
            ep3_at_op    <= MEM_READ;
            ep3_at_addr  <= '0;
            ep3_at_wdata <= '0;
            ep3_at_cmp   <= '0;
            ep3_at_old   <= '0;
            ep3_err_lat  <= 1'b0;
        end else begin
            case (ep3_st)
            EP3_IDLE: begin
                if (noc_s_req_valid[NOC_EP_LINK] && noc_s_req_ready[NOC_EP_LINK]) begin
                    ep3_src_ep   <= noc_s_req_src_ep[NOC_EP_LINK];
                    ep3_vc       <= noc_s_req_vc[NOC_EP_LINK];
                    ep3_tag      <= noc_s_req_tag[NOC_EP_LINK];
                    ep3_err_lat  <= 1'b0;
                    if (noc_s_req_op[NOC_EP_LINK] == MEM_READ) begin
                        ep3_st <= EP3_RD_RESP;
                    end else if (noc_s_req_op[NOC_EP_LINK] == MEM_WRITE) begin
                        ep3_st <= noc_s_req_burst_last[NOC_EP_LINK] ? EP3_WR_RESP : EP3_WR_DATA;
                    end else begin
                        ep3_at_op    <= noc_s_req_op[NOC_EP_LINK];
                        ep3_at_addr  <= noc_s_req_addr[NOC_EP_LINK];
                        ep3_at_wdata <= noc_s_req_wdata[NOC_EP_LINK];
                        ep3_at_cmp   <= noc_s_req_cmp[NOC_EP_LINK];
                        ep3_st       <= EP3_AT_RD;
                    end
                end
            end

            EP3_RD_RESP: begin
                if (rt_resp_valid && rt_resp_ready && rt_resp_last)
                    ep3_st <= EP3_IDLE;
            end

            EP3_WR_DATA: begin
                if (rt_resp_valid) begin
                    ep3_err_lat <= (rt_resp_code != 2'd0);
                    ep3_at_old  <= '0;
                    ep3_st      <= EP3_WR_DRAIN;
                end else if (noc_s_req_valid[NOC_EP_LINK] && noc_s_req_ready[NOC_EP_LINK]) begin
                    if (noc_s_req_burst_last[NOC_EP_LINK])
                        ep3_st <= EP3_WR_RESP;
                end
            end

            EP3_WR_DRAIN: begin
                if (noc_s_req_valid[NOC_EP_LINK] && noc_s_req_burst_last[NOC_EP_LINK])
                    ep3_st <= EP3_AT_RESP;
            end

            EP3_WR_RESP: begin
                if (rt_resp_valid && rt_resp_ready)
                    ep3_st <= EP3_IDLE;
            end

            EP3_AT_RD: begin
                if (rt_resp_valid) begin
                    ep3_at_old  <= rt_resp_data;
                    ep3_err_lat <= (rt_resp_code != 2'd0);
                    if ((rt_resp_code == 2'd0) &&
                        atomic_stores(ep3_at_op, rt_resp_data, ep3_at_wdata, ep3_at_cmp))
                        ep3_st <= EP3_AT_WR;
                    else
                        ep3_st <= EP3_AT_RESP;
                end
            end

            EP3_AT_WR: begin
                if (rt_req_ready)
                    ep3_st <= EP3_AT_WR_WAIT;
            end

            EP3_AT_WR_WAIT: begin
                if (rt_resp_valid) begin
                    ep3_err_lat <= ep3_err_lat || (rt_resp_code != 2'd0);
                    ep3_st      <= EP3_AT_RESP;
                end
            end

            EP3_AT_RESP: begin
                if (noc_s_resp_ready[NOC_EP_LINK])
                    ep3_st <= EP3_IDLE;
            end

            default: ep3_st <= EP3_IDLE;
            endcase
        end
    end

    // ---------------------------------------------------------------
    // 4-Endpoint, 3-VC Hard-QoS NoC Instance
    // ---------------------------------------------------------------
    lm1_noc #(
        .NUM_EPS           (NUM_EPS),
        .NUM_VCS           (3),
        .TILES_PER_CLUSTER (TILES_PER_CLUSTER),
        .MAX_DEFER         (NOC_MAX_DEFER),
        .TAG_W             (NOC_TAG_W)
    ) u_noc (
        .clk               (clk),
        .rst_n             (core_rst_n),
        .m_req_valid       (noc_m_req_valid),
        .m_req_ready       (noc_m_req_ready),
        .m_req_vc          (noc_m_req_vc),
        .m_req_op          (noc_m_req_op),
        .m_req_addr        (noc_m_req_addr),
        .m_req_wdata       (noc_m_req_wdata),
        .m_req_cmp         (noc_m_req_cmp),
        .m_req_be          (noc_m_req_be),
        .m_req_burst_len   (noc_m_req_burst_len),
        .m_req_burst_last  (noc_m_req_burst_last),
        .m_req_tag         (noc_m_req_tag),
        .m_resp_valid      (noc_m_resp_valid),
        .m_resp_ready      (noc_m_resp_ready),
        .m_resp_vc         (noc_m_resp_vc),
        .m_resp_tag        (noc_m_resp_tag),
        .m_resp_data       (noc_m_resp_data),
        .m_resp_last       (noc_m_resp_last),
        .m_resp_err        (noc_m_resp_err),
        .s_req_valid       (noc_s_req_valid),
        .s_req_ready       (noc_s_req_ready),
        .s_req_src_ep      (noc_s_req_src_ep),
        .s_req_vc          (noc_s_req_vc),
        .s_req_op          (noc_s_req_op),
        .s_req_addr        (noc_s_req_addr),
        .s_req_wdata       (noc_s_req_wdata),
        .s_req_cmp         (noc_s_req_cmp),
        .s_req_be          (noc_s_req_be),
        .s_req_burst_len   (noc_s_req_burst_len),
        .s_req_burst_last  (noc_s_req_burst_last),
        .s_req_tag         (noc_s_req_tag),
        .s_resp_valid      (noc_s_resp_valid),
        .s_resp_ready      (noc_s_resp_ready),
        .s_resp_dst_ep     (noc_s_resp_dst_ep),
        .s_resp_vc         (noc_s_resp_vc),
        .s_resp_tag        (noc_s_resp_tag),
        .s_resp_data       (noc_s_resp_data),
        .s_resp_last       (noc_s_resp_last),
        .s_resp_err        (noc_s_resp_err),
        .rmq_tx_valid      (rmq_tx_valid),
        .rmq_tx_ready      (rmq_tx_ready),
        .rmq_tx_vc         (rmq_tx_vc),
        .rmq_tx_write      (rmq_tx_write),
        .rmq_tx_tile       (rmq_tx_tile),
        .rmq_tx_queue      (rmq_tx_queue),
        .rmq_tx_wdata      (rmq_tx_wdata),
        .rmq_tx_tag        (rmq_tx_tag),
        .rmq_rx_valid      (rmq_rx_valid),
        .rmq_rx_ready      (rmq_rx_ready),
        .rmq_rx_src_ep     (rmq_rx_src_ep),
        .rmq_rx_vc         (rmq_rx_vc),
        .rmq_rx_write      (rmq_rx_write),
        .rmq_rx_tile       (rmq_rx_tile),
        .rmq_rx_queue      (rmq_rx_queue),
        .rmq_rx_wdata      (rmq_rx_wdata),
        .rmq_rx_tag        (rmq_rx_tag),
        .rmq_ack_tx_valid  (rmq_ack_tx_valid),
        .rmq_ack_tx_ready  (rmq_ack_tx_ready),
        .rmq_ack_tx_dst_ep (rmq_ack_tx_dst_ep),
        .rmq_ack_tx_ok     (rmq_ack_tx_ok),
        .rmq_ack_tx_noroute(rmq_ack_tx_noroute),
        .rmq_ack_tx_rdata  (rmq_ack_tx_rdata),
        .rmq_ack_tx_tag    (rmq_ack_tx_tag),
        .rmq_ack_rx_valid  (rmq_ack_rx_valid),
        .rmq_ack_rx_ready  (rmq_ack_rx_ready),
        .rmq_ack_rx_ok     (rmq_ack_rx_ok),
        .rmq_ack_rx_noroute(rmq_ack_rx_noroute),
        .rmq_ack_rx_rdata  (rmq_ack_rx_rdata),
        .rmq_ack_rx_tag    (rmq_ack_rx_tag)
    );

    // ---------------------------------------------------------------
    // Cluster 0 (EP0, Tiles 0 .. TILES_PER_CLUSTER-1)
    // ---------------------------------------------------------------
    lm1_cluster #(
        .CLUSTER_ID        (0),
        .NUM_CLUSTERS      (NUM_CLUSTERS),
        .TILES_PER_CLUSTER (TILES_PER_CLUSTER),
        .TILE_MEM_LOG2     (TILE_MEM_LOG2),
        .CLUSTER_MEM_LOG2  (CLUSTER_MEM_LOG2),
        .XBAR_LATENCY      (XBAR_LATENCY),
        .NOC_ENABLE        (1'b1),
        .NOC_TAG_W         (NOC_TAG_W)
    ) u_cluster0 (
        .clk                    (clk),
        .rst_n                  (tiles_rst_n),
        .tile_halted            (c0_tile_halted),
        .ext_mem_en             (c0_ext_mem_en),
        .ext_mem_we             (c0_ext_mem_we),
        .ext_mem_addr           (c0_ext_mem_addr),
        .ext_mem_wdata          (c0_ext_mem_wdata),
        .ext_mem_rdata          (c0_ext_mem_rdata),
        .dbg_reg_addr           (c0_dbg_reg_addr),
        .dbg_reg_data           (c0_dbg_reg_data),
        .cfg_shared_base        (ADDR_SHARED_BASE),
        .cfg_shared_limit       (ADDR_SHARED_LIMIT),
        // Outbound NoC master (EP0)
        .noc_m_req_valid        (noc_m_req_valid[NOC_EP_CL0]),
        .noc_m_req_ready        (noc_m_req_ready[NOC_EP_CL0]),
        .noc_m_req_vc           (noc_m_req_vc[NOC_EP_CL0]),
        .noc_m_req_op           (noc_m_req_op[NOC_EP_CL0]),
        .noc_m_req_addr         (noc_m_req_addr[NOC_EP_CL0]),
        .noc_m_req_wdata        (noc_m_req_wdata[NOC_EP_CL0]),
        .noc_m_req_cmp          (noc_m_req_cmp[NOC_EP_CL0]),
        .noc_m_req_be           (noc_m_req_be[NOC_EP_CL0]),
        .noc_m_req_burst_len    (noc_m_req_burst_len[NOC_EP_CL0]),
        .noc_m_req_burst_last   (noc_m_req_burst_last[NOC_EP_CL0]),
        .noc_m_req_tag          (noc_m_req_tag[NOC_EP_CL0]),
        .noc_m_resp_valid       (noc_m_resp_valid[NOC_EP_CL0]),
        .noc_m_resp_ready       (noc_m_resp_ready[NOC_EP_CL0]),
        .noc_m_resp_vc          (noc_m_resp_vc[NOC_EP_CL0]),
        .noc_m_resp_tag         (noc_m_resp_tag[NOC_EP_CL0]),
        .noc_m_resp_data        (noc_m_resp_data[NOC_EP_CL0]),
        .noc_m_resp_last        (noc_m_resp_last[NOC_EP_CL0]),
        .noc_m_resp_err         (noc_m_resp_err[NOC_EP_CL0]),
        // Inbound NoC slave (EP0)
        .noc_s_req_valid        (noc_s_req_valid[NOC_EP_CL0]),
        .noc_s_req_ready        (noc_s_req_ready[NOC_EP_CL0]),
        .noc_s_req_src_ep       (noc_s_req_src_ep[NOC_EP_CL0]),
        .noc_s_req_vc           (noc_s_req_vc[NOC_EP_CL0]),
        .noc_s_req_op           (noc_s_req_op[NOC_EP_CL0]),
        .noc_s_req_addr         (noc_s_req_addr[NOC_EP_CL0]),
        .noc_s_req_wdata        (noc_s_req_wdata[NOC_EP_CL0]),
        .noc_s_req_cmp          (noc_s_req_cmp[NOC_EP_CL0]),
        .noc_s_req_be           (noc_s_req_be[NOC_EP_CL0]),
        .noc_s_req_burst_len    (noc_s_req_burst_len[NOC_EP_CL0]),
        .noc_s_req_burst_last   (noc_s_req_burst_last[NOC_EP_CL0]),
        .noc_s_req_tag          (noc_s_req_tag[NOC_EP_CL0]),
        .noc_s_resp_valid       (noc_s_resp_valid[NOC_EP_CL0]),
        .noc_s_resp_ready       (noc_s_resp_ready[NOC_EP_CL0]),
        .noc_s_resp_dst_ep      (noc_s_resp_dst_ep[NOC_EP_CL0]),
        .noc_s_resp_vc          (noc_s_resp_vc[NOC_EP_CL0]),
        .noc_s_resp_tag         (noc_s_resp_tag[NOC_EP_CL0]),
        .noc_s_resp_data        (noc_s_resp_data[NOC_EP_CL0]),
        .noc_s_resp_last        (noc_s_resp_last[NOC_EP_CL0]),
        .noc_s_resp_err         (noc_s_resp_err[NOC_EP_CL0]),
        // Inter-cluster RMQ [0]
        .noc_rmq_tx_valid       (rmq_tx_valid[0]),
        .noc_rmq_tx_ready       (rmq_tx_ready[0]),
        .noc_rmq_tx_vc          (rmq_tx_vc[0]),
        .noc_rmq_tx_write       (rmq_tx_write[0]),
        .noc_rmq_tx_tile        (rmq_tx_tile[0]),
        .noc_rmq_tx_queue       (rmq_tx_queue[0]),
        .noc_rmq_tx_wdata       (rmq_tx_wdata[0]),
        .noc_rmq_tx_tag         (rmq_tx_tag[0]),
        .noc_rmq_ack_rx_valid   (rmq_ack_rx_valid[0]),
        .noc_rmq_ack_rx_ready   (rmq_ack_rx_ready[0]),
        .noc_rmq_ack_rx_ok      (rmq_ack_rx_ok[0]),
        .noc_rmq_ack_rx_noroute (rmq_ack_rx_noroute[0]),
        .noc_rmq_ack_rx_rdata   (rmq_ack_rx_rdata[0]),
        .noc_rmq_ack_rx_tag     (rmq_ack_rx_tag[0]),
        .noc_rmq_rx_valid       (rmq_rx_valid[0]),
        .noc_rmq_rx_ready       (rmq_rx_ready[0]),
        .noc_rmq_rx_src_ep      (rmq_rx_src_ep[0]),
        .noc_rmq_rx_vc          (rmq_rx_vc[0]),
        .noc_rmq_rx_write       (rmq_rx_write[0]),
        .noc_rmq_rx_tile        (rmq_rx_tile[0]),
        .noc_rmq_rx_queue       (rmq_rx_queue[0]),
        .noc_rmq_rx_wdata       (rmq_rx_wdata[0]),
        .noc_rmq_rx_tag         (rmq_rx_tag[0]),
        .noc_rmq_ack_tx_valid   (rmq_ack_tx_valid[0]),
        .noc_rmq_ack_tx_ready   (rmq_ack_tx_ready[0]),
        .noc_rmq_ack_tx_dst_ep  (rmq_ack_tx_dst_ep[0]),
        .noc_rmq_ack_tx_ok      (rmq_ack_tx_ok[0]),
        .noc_rmq_ack_tx_noroute (rmq_ack_tx_noroute[0]),
        .noc_rmq_ack_tx_rdata   (rmq_ack_tx_rdata[0]),
        .noc_rmq_ack_tx_tag     (rmq_ack_tx_tag[0]),
        // Tile 0 Q0/Q1 MegaPad doorbell hooks
        .ext_t0_q0_wr_en        (c0_t0_q0_wr_en),
        .ext_t0_q0_wr_data      (c0_t0_q0_wr_data),
        .ext_t0_q0_wr_ready     (c0_t0_q0_wr_ready),
        .ext_t0_q1_rd_en        (c0_t0_q1_rd_en),
        .ext_t0_q1_rd_data      (c0_t0_q1_rd_data),
        .ext_t0_q1_rd_valid     (c0_t0_q1_rd_valid),
        // Boot & TACC.STORE write port
        .dma_wr_valid           (c0_dma_wr_valid),
        .dma_wr_ready           (c0_dma_wr_ready),
        .dma_wr_addr            (mw_addr),
        .dma_wr_data            (mw_data),
        .dma_wr_error           (c0_dma_wr_error)
    );

    // ---------------------------------------------------------------
    // Cluster 1 (EP1, Tiles TILES_PER_CLUSTER .. 2*TILES_PER_CLUSTER-1)
    // ---------------------------------------------------------------
    lm1_cluster #(
        .CLUSTER_ID        (1),
        .NUM_CLUSTERS      (NUM_CLUSTERS),
        .TILES_PER_CLUSTER (TILES_PER_CLUSTER),
        .TILE_MEM_LOG2     (TILE_MEM_LOG2),
        .CLUSTER_MEM_LOG2  (CLUSTER_MEM_LOG2),
        .XBAR_LATENCY      (XBAR_LATENCY),
        .NOC_ENABLE        (1'b1),
        .NOC_TAG_W         (NOC_TAG_W)
    ) u_cluster1 (
        .clk                    (clk),
        .rst_n                  (tiles_rst_n),
        .tile_halted            (c1_tile_halted),
        .ext_mem_en             (c1_ext_mem_en),
        .ext_mem_we             (c1_ext_mem_we),
        .ext_mem_addr           (c1_ext_mem_addr),
        .ext_mem_wdata          (c1_ext_mem_wdata),
        .ext_mem_rdata          (c1_ext_mem_rdata),
        .dbg_reg_addr           (c1_dbg_reg_addr),
        .dbg_reg_data           (c1_dbg_reg_data),
        .cfg_shared_base        (ADDR_SHARED_BASE),
        .cfg_shared_limit       (ADDR_SHARED_LIMIT),
        // Outbound NoC master (EP1)
        .noc_m_req_valid        (noc_m_req_valid[NOC_EP_CL1]),
        .noc_m_req_ready        (noc_m_req_ready[NOC_EP_CL1]),
        .noc_m_req_vc           (noc_m_req_vc[NOC_EP_CL1]),
        .noc_m_req_op           (noc_m_req_op[NOC_EP_CL1]),
        .noc_m_req_addr         (noc_m_req_addr[NOC_EP_CL1]),
        .noc_m_req_wdata        (noc_m_req_wdata[NOC_EP_CL1]),
        .noc_m_req_cmp          (noc_m_req_cmp[NOC_EP_CL1]),
        .noc_m_req_be           (noc_m_req_be[NOC_EP_CL1]),
        .noc_m_req_burst_len    (noc_m_req_burst_len[NOC_EP_CL1]),
        .noc_m_req_burst_last   (noc_m_req_burst_last[NOC_EP_CL1]),
        .noc_m_req_tag          (noc_m_req_tag[NOC_EP_CL1]),
        .noc_m_resp_valid       (noc_m_resp_valid[NOC_EP_CL1]),
        .noc_m_resp_ready       (noc_m_resp_ready[NOC_EP_CL1]),
        .noc_m_resp_vc          (noc_m_resp_vc[NOC_EP_CL1]),
        .noc_m_resp_tag         (noc_m_resp_tag[NOC_EP_CL1]),
        .noc_m_resp_data        (noc_m_resp_data[NOC_EP_CL1]),
        .noc_m_resp_last        (noc_m_resp_last[NOC_EP_CL1]),
        .noc_m_resp_err         (noc_m_resp_err[NOC_EP_CL1]),
        // Inbound NoC slave (EP1)
        .noc_s_req_valid        (noc_s_req_valid[NOC_EP_CL1]),
        .noc_s_req_ready        (noc_s_req_ready[NOC_EP_CL1]),
        .noc_s_req_src_ep       (noc_s_req_src_ep[NOC_EP_CL1]),
        .noc_s_req_vc           (noc_s_req_vc[NOC_EP_CL1]),
        .noc_s_req_op           (noc_s_req_op[NOC_EP_CL1]),
        .noc_s_req_addr         (noc_s_req_addr[NOC_EP_CL1]),
        .noc_s_req_wdata        (noc_s_req_wdata[NOC_EP_CL1]),
        .noc_s_req_cmp          (noc_s_req_cmp[NOC_EP_CL1]),
        .noc_s_req_be           (noc_s_req_be[NOC_EP_CL1]),
        .noc_s_req_burst_len    (noc_s_req_burst_len[NOC_EP_CL1]),
        .noc_s_req_burst_last   (noc_s_req_burst_last[NOC_EP_CL1]),
        .noc_s_req_tag          (noc_s_req_tag[NOC_EP_CL1]),
        .noc_s_resp_valid       (noc_s_resp_valid[NOC_EP_CL1]),
        .noc_s_resp_ready       (noc_s_resp_ready[NOC_EP_CL1]),
        .noc_s_resp_dst_ep      (noc_s_resp_dst_ep[NOC_EP_CL1]),
        .noc_s_resp_vc          (noc_s_resp_vc[NOC_EP_CL1]),
        .noc_s_resp_tag         (noc_s_resp_tag[NOC_EP_CL1]),
        .noc_s_resp_data        (noc_s_resp_data[NOC_EP_CL1]),
        .noc_s_resp_last        (noc_s_resp_last[NOC_EP_CL1]),
        .noc_s_resp_err         (noc_s_resp_err[NOC_EP_CL1]),
        // Inter-cluster RMQ [1]
        .noc_rmq_tx_valid       (rmq_tx_valid[1]),
        .noc_rmq_tx_ready       (rmq_tx_ready[1]),
        .noc_rmq_tx_vc          (rmq_tx_vc[1]),
        .noc_rmq_tx_write       (rmq_tx_write[1]),
        .noc_rmq_tx_tile        (rmq_tx_tile[1]),
        .noc_rmq_tx_queue       (rmq_tx_queue[1]),
        .noc_rmq_tx_wdata       (rmq_tx_wdata[1]),
        .noc_rmq_tx_tag         (rmq_tx_tag[1]),
        .noc_rmq_ack_rx_valid   (rmq_ack_rx_valid[1]),
        .noc_rmq_ack_rx_ready   (rmq_ack_rx_ready[1]),
        .noc_rmq_ack_rx_ok      (rmq_ack_rx_ok[1]),
        .noc_rmq_ack_rx_noroute (rmq_ack_rx_noroute[1]),
        .noc_rmq_ack_rx_rdata   (rmq_ack_rx_rdata[1]),
        .noc_rmq_ack_rx_tag     (rmq_ack_rx_tag[1]),
        .noc_rmq_rx_valid       (rmq_rx_valid[1]),
        .noc_rmq_rx_ready       (rmq_rx_ready[1]),
        .noc_rmq_rx_src_ep      (rmq_rx_src_ep[1]),
        .noc_rmq_rx_vc          (rmq_rx_vc[1]),
        .noc_rmq_rx_write       (rmq_rx_write[1]),
        .noc_rmq_rx_tile        (rmq_rx_tile[1]),
        .noc_rmq_rx_queue       (rmq_rx_queue[1]),
        .noc_rmq_rx_wdata       (rmq_rx_wdata[1]),
        .noc_rmq_rx_tag         (rmq_rx_tag[1]),
        .noc_rmq_ack_tx_valid   (rmq_ack_tx_valid[1]),
        .noc_rmq_ack_tx_ready   (rmq_ack_tx_ready[1]),
        .noc_rmq_ack_tx_dst_ep  (rmq_ack_tx_dst_ep[1]),
        .noc_rmq_ack_tx_ok      (rmq_ack_tx_ok[1]),
        .noc_rmq_ack_tx_noroute (rmq_ack_tx_noroute[1]),
        .noc_rmq_ack_tx_rdata   (rmq_ack_tx_rdata[1]),
        .noc_rmq_ack_tx_tag     (rmq_ack_tx_tag[1]),
        // Cluster 1 has no direct host doorbell attachment
        .ext_t0_q0_wr_en        (1'b0),
        .ext_t0_q0_wr_data      ('0),
        .ext_t0_q0_wr_ready     (),
        .ext_t0_q1_rd_en        (1'b0),
        .ext_t0_q1_rd_data      (),
        .ext_t0_q1_rd_valid     (),
        // TACC.STORE write port
        .dma_wr_valid           (c1_dma_wr_valid),
        .dma_wr_ready           (c1_dma_wr_ready),
        .dma_wr_addr            (mw_addr),
        .dma_wr_data            (mw_data),
        .dma_wr_error           (c1_dma_wr_error)
    );

endmodule
