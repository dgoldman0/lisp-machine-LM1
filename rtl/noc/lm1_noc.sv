// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 4-Endpoint, 3-Virtual-Channel Hard-QoS Network-on-Chip (NoC)
//
// Implements the Revision 0.2 Leviathan chiplet inter-cluster fabric
// (spec/04-soc.md § 6 & § 7):
//   - 4 Endpoints:
//       EP0 (2'd0): Cluster 0 (Tiles 0..TILES_PER_CLUSTER-1, 0x0002_1000_0000)
//       EP1 (2'd1): Cluster 1 (Tiles N..2N-1,                0x0002_1080_0000)
//       EP2 (2'd2): Private LPDDR4X/5                       (0x0004_0000_0000)
//       EP3 (2'd3): MegaPad Host Link / Lent Memory         (0x0000_0000_0000)
//   - 3 Virtual Channels with Hard QoS + Bounded Anti-Starvation:
//       VC0 (2'd0): Mutator data / Q0,Q1,Q3 application messaging
//       VC1 (2'd1): GC movement engines (64-byte bursts) & Q2 GC messaging
//       VC2 (2'd2): High-priority control / thread start / safepoints / link
//     Strict priority VC2 > VC1 > VC0 per destination endpoint, paired with
//     per-endpoint bounded deferral counters (MAX_DEFER) that elevate a
//     waiting VC0 or VC1 requester for 1 guaranteed grant so no VC starves.
//     Within a VC, requesters arbitrate round-robin.
//   - Full transaction semantics:
//       MEM_READ, MEM_WRITE, MEM_CAS, MEM_FAA, 8-bit byte enables (be),
//       64-byte (8-word) burst framing (burst_len 1..8, burst_last) with
//       per-destination burst lock so multi-beat bursts are never interleaved,
//       and home-acknowledged responses on an independent response fabric
//       (protocol deadlock-free).
//   - Inter-cluster Remote Message Queue (RMQ) channel between EP0 and EP1
//     routing SEND/RECV/TRY.RECV by global tile ID (VC1 for Q2, VC0 for
//     Q0/Q1/Q3).
// ============================================================================
module lm1_noc
    import lm1_pkg::*;
#(
    parameter int NUM_EPS           = 4,
    parameter int NUM_VCS           = 3,
    parameter int TILES_PER_CLUSTER = 8,
    parameter int MAX_DEFER         = 8,
    parameter int TAG_W             = 8
)
(
    input  logic                       clk,
    input  logic                       rst_n,

    // ---------------------------------------------------------------
    // Master request ports (requests injected BY endpoints 0..3)
    // ---------------------------------------------------------------
    input  logic [NUM_EPS-1:0]         m_req_valid,
    output logic [NUM_EPS-1:0]         m_req_ready,
    input  logic [1:0]                 m_req_vc         [0:NUM_EPS-1],
    input  mem_op_t                    m_req_op         [0:NUM_EPS-1],
    input  logic [XLEN-1:0]            m_req_addr       [0:NUM_EPS-1],
    input  logic [XLEN-1:0]            m_req_wdata      [0:NUM_EPS-1],
    input  logic [XLEN-1:0]            m_req_cmp        [0:NUM_EPS-1],
    input  logic [XLEN/8-1:0]          m_req_be         [0:NUM_EPS-1],
    input  logic [3:0]                 m_req_burst_len  [0:NUM_EPS-1],
    input  logic [NUM_EPS-1:0]         m_req_burst_last,
    input  logic [TAG_W-1:0]           m_req_tag        [0:NUM_EPS-1],

    // Master response ports (responses delivered TO endpoints 0..3)
    output logic [NUM_EPS-1:0]         m_resp_valid,
    input  logic [NUM_EPS-1:0]         m_resp_ready,
    output logic [1:0]                 m_resp_vc        [0:NUM_EPS-1],
    output logic [TAG_W-1:0]           m_resp_tag       [0:NUM_EPS-1],
    output logic [XLEN-1:0]            m_resp_data      [0:NUM_EPS-1],
    output logic [NUM_EPS-1:0]         m_resp_last,
    output logic [NUM_EPS-1:0]         m_resp_err,

    // ---------------------------------------------------------------
    // Slave request ports (requests delivered TO home endpoints 0..3)
    // ---------------------------------------------------------------
    output logic [NUM_EPS-1:0]         s_req_valid,
    input  logic [NUM_EPS-1:0]         s_req_ready,
    output logic [1:0]                 s_req_src_ep     [0:NUM_EPS-1],
    output logic [1:0]                 s_req_vc         [0:NUM_EPS-1],
    output mem_op_t                    s_req_op         [0:NUM_EPS-1],
    output logic [XLEN-1:0]            s_req_addr       [0:NUM_EPS-1],
    output logic [XLEN-1:0]            s_req_wdata      [0:NUM_EPS-1],
    output logic [XLEN-1:0]            s_req_cmp        [0:NUM_EPS-1],
    output logic [XLEN/8-1:0]          s_req_be         [0:NUM_EPS-1],
    output logic [3:0]                 s_req_burst_len  [0:NUM_EPS-1],
    output logic [NUM_EPS-1:0]         s_req_burst_last,
    output logic [TAG_W-1:0]           s_req_tag        [0:NUM_EPS-1],

    // Slave response ports (home responses injected BY endpoints 0..3)
    input  logic [NUM_EPS-1:0]         s_resp_valid,
    output logic [NUM_EPS-1:0]         s_resp_ready,
    input  logic [1:0]                 s_resp_dst_ep    [0:NUM_EPS-1],
    input  logic [1:0]                 s_resp_vc        [0:NUM_EPS-1],
    input  logic [TAG_W-1:0]           s_resp_tag       [0:NUM_EPS-1],
    input  logic [XLEN-1:0]            s_resp_data      [0:NUM_EPS-1],
    input  logic [NUM_EPS-1:0]         s_resp_last,
    input  logic [NUM_EPS-1:0]         s_resp_err,

    // ---------------------------------------------------------------
    // Inter-Cluster Remote Message Queue Plane (EP0 <-> EP1)
    // ---------------------------------------------------------------
    input  logic [1:0]                 rmq_tx_valid,
    output logic [1:0]                 rmq_tx_ready,
    input  logic [1:0]                 rmq_tx_vc        [0:1],
    input  logic [1:0]                 rmq_tx_write,
    input  logic [XLEN-1:0]            rmq_tx_tile      [0:1],
    input  logic [1:0]                 rmq_tx_queue     [0:1],
    input  logic [XLEN-1:0]            rmq_tx_wdata     [0:1],
    input  logic [TAG_W-1:0]           rmq_tx_tag       [0:1],

    output logic [1:0]                 rmq_rx_valid,
    input  logic [1:0]                 rmq_rx_ready,
    output logic [1:0]                 rmq_rx_src_ep    [0:1],
    output logic [1:0]                 rmq_rx_vc        [0:1],
    output logic [1:0]                 rmq_rx_write,
    output logic [XLEN-1:0]            rmq_rx_tile      [0:1],
    output logic [1:0]                 rmq_rx_queue     [0:1],
    output logic [XLEN-1:0]            rmq_rx_wdata     [0:1],
    output logic [TAG_W-1:0]           rmq_rx_tag       [0:1],

    input  logic [1:0]                 rmq_ack_tx_valid,
    output logic [1:0]                 rmq_ack_tx_ready,
    input  logic [1:0]                 rmq_ack_tx_dst_ep [0:1],
    input  logic [1:0]                 rmq_ack_tx_ok,
    input  logic [1:0]                 rmq_ack_tx_noroute,
    input  logic [XLEN-1:0]            rmq_ack_tx_rdata  [0:1],
    input  logic [TAG_W-1:0]           rmq_ack_tx_tag    [0:1],

    output logic [1:0]                 rmq_ack_rx_valid,
    input  logic [1:0]                 rmq_ack_rx_ready,
    output logic [1:0]                 rmq_ack_rx_ok,
    output logic [1:0]                 rmq_ack_rx_noroute,
    output logic [XLEN-1:0]            rmq_ack_rx_rdata  [0:1],
    output logic [TAG_W-1:0]           rmq_ack_rx_tag    [0:1]
);

    // ---------------------------------------------------------------
    // 48-bit Disjoint Address Map Home Routing (spec/04-soc.md § 7.3)
    // ---------------------------------------------------------------
    logic [NUM_EPS-1:0] route_ok;
    logic [1:0]         route_dst [0:NUM_EPS-1];

    generate
        for (genvar s = 0; s < NUM_EPS; s++) begin : g_route
            always_comb begin
                logic [3:0] tile_idx;
                tile_idx     = m_req_addr[s][23:20];
                route_ok[s]  = 1'b0;
                route_dst[s] = NOC_EP_CL0;
                if (m_req_addr[s] < ADDR_SHARED_LIMIT) begin
                    // 0x0000_0000_0000 .. 0x0000_FFFF_FFFF -> EP3 (MegaPad lent memory)
                    route_ok[s]  = 1'b1;
                    route_dst[s] = NOC_EP_LINK;
                end else if (m_req_addr[s] >= ADDR_CL0_SRAM_BASE &&
                             m_req_addr[s] <  ADDR_CL0_SRAM_LIMIT) begin
                    // 0x0002_1000_0000 .. 0x0002_107F_FFFF -> EP0 (Cluster 0 SRAM)
                    route_ok[s]  = 1'b1;
                    route_dst[s] = NOC_EP_CL0;
                end else if (m_req_addr[s] >= ADDR_CL1_SRAM_BASE &&
                             m_req_addr[s] <  ADDR_CL1_SRAM_LIMIT) begin
                    // 0x0002_1080_0000 .. 0x0002_10FF_FFFF -> EP1 (Cluster 1 SRAM)
                    route_ok[s]  = 1'b1;
                    route_dst[s] = NOC_EP_CL1;
                end else if (m_req_addr[s] >= ADDR_LPDDR_BASE &&
                             m_req_addr[s] <  ADDR_LPDDR_LIMIT) begin
                    // 0x0004_0000_0000 .. 0x0004_FFFF_FFFF -> EP2 (Private LPDDR4X/5)
                    route_ok[s]  = 1'b1;
                    route_dst[s] = NOC_EP_LPDDR;
                end else if (m_req_addr[s] >= ADDR_GLOBAL_TILE_BASE &&
                             m_req_addr[s] <  ADDR_GLOBAL_TILE_LIMIT) begin
                    // 0x0002_0000_0000 .. 0x0002_00FF_FFFF -> Global Tile SRAM (1 MiB stride)
                    if ({28'd0, tile_idx} < TILES_PER_CLUSTER) begin
                        route_ok[s]  = 1'b1;
                        route_dst[s] = NOC_EP_CL0;
                    end else if ({28'd0, tile_idx} < 2 * TILES_PER_CLUSTER) begin
                        route_ok[s]  = 1'b1;
                        route_dst[s] = NOC_EP_CL1;
                    end
                end
            end
        end
    endgenerate

    // ---------------------------------------------------------------
    // Unmapped-address error responder (1 slot per requesting EP)
    // ---------------------------------------------------------------
    logic [NUM_EPS-1:0] err_pending;
    logic [1:0]         err_vc   [0:NUM_EPS-1];
    logic [TAG_W-1:0]   err_tag  [0:NUM_EPS-1];

    // ---------------------------------------------------------------
    // REQUEST PLANE: Per-Destination 3-VC Hard-QoS + Anti-Starvation
    // ---------------------------------------------------------------
    logic [NUM_EPS-1:0] req_burst_lock;
    logic [1:0]         req_burst_owner [0:NUM_EPS-1];
    logic [1:0]         req_rr_ptr      [0:NUM_EPS-1][0:NUM_VCS-1];
    logic [7:0]         req_defer_vc0   [0:NUM_EPS-1];
    logic [7:0]         req_defer_vc1   [0:NUM_EPS-1];

    logic [NUM_EPS-1:0] req_grant_valid;
    logic [1:0]         req_grant_src   [0:NUM_EPS-1];
    logic [1:0]         req_grant_vc    [0:NUM_EPS-1];
    logic [NUM_VCS-1:0] req_has_vc      [0:NUM_EPS-1];

    always_comb begin
        logic [NUM_VCS-1:0] vc_present;
        logic [1:0]         sel_vc;
        logic               found;
        logic [1:0]         win_s;
        int                 owner;
        int                 cand;

        vc_present = '0;
        sel_vc     = NOC_VC_MUTATOR;
        found      = 1'b0;
        win_s      = 2'd0;
        owner      = 0;
        cand       = 0;

        for (int s = 0; s < NUM_EPS; s++)
            m_req_ready[s] = 1'b0;

        for (int d = 0; d < NUM_EPS; d++) begin
            vc_present = '0;
            for (int s = 0; s < NUM_EPS; s++) begin
                if (m_req_valid[s] && route_ok[s] && (route_dst[s] == 2'(d))) begin
                    if (m_req_vc[s] < 2'(NUM_VCS))
                        vc_present[m_req_vc[s]] = 1'b1;
                end
            end
            req_has_vc[d] = vc_present;

            found  = 1'b0;
            sel_vc = NOC_VC_MUTATOR;
            win_s  = 2'd0;
            owner  = int'(req_burst_owner[d]);

            if (req_burst_lock[d]) begin
                // Continue multi-beat burst without interleaving
                if (m_req_valid[owner] && route_ok[owner] &&
                    (route_dst[owner] == 2'(d))) begin
                    found  = 1'b1;
                    win_s  = req_burst_owner[d];
                    sel_vc = m_req_vc[owner];
                end
            end else if (vc_present != '0) begin
                // Bounded anti-starvation elevation, then strict VC2 > VC1 > VC0
                if (vc_present[0] && (req_defer_vc0[d] >= 8'(MAX_DEFER)))
                    sel_vc = NOC_VC_MUTATOR;
                else if (vc_present[1] && (req_defer_vc1[d] >= 8'(MAX_DEFER)))
                    sel_vc = NOC_VC_GC;
                else if (vc_present[2])
                    sel_vc = NOC_VC_CTRL;
                else if (vc_present[1])
                    sel_vc = NOC_VC_GC;
                else
                    sel_vc = NOC_VC_MUTATOR;

                // Round-robin within the winning VC
                for (int k = 0; k < NUM_EPS; k++) begin
                    cand = (int'(req_rr_ptr[d][sel_vc]) + k) % NUM_EPS;
                    if (!found && m_req_valid[cand] && route_ok[cand] &&
                        (route_dst[cand] == 2'(d)) && (m_req_vc[cand] == sel_vc)) begin
                        found = 1'b1;
                        win_s = 2'(cand);
                    end
                end
            end

            req_grant_valid[d]  = found;
            req_grant_src[d]    = win_s;
            req_grant_vc[d]     = sel_vc;

            s_req_valid[d]      = found;
            s_req_src_ep[d]     = win_s;
            s_req_vc[d]         = m_req_vc[win_s];
            s_req_op[d]         = m_req_op[win_s];
            s_req_addr[d]       = m_req_addr[win_s];
            s_req_wdata[d]      = m_req_wdata[win_s];
            s_req_cmp[d]        = m_req_cmp[win_s];
            s_req_be[d]         = m_req_be[win_s];
            s_req_burst_len[d]  = m_req_burst_len[win_s];
            s_req_burst_last[d] = m_req_burst_last[win_s];
            s_req_tag[d]        = m_req_tag[win_s];

            if (found)
                m_req_ready[win_s] = s_req_ready[d];
        end

        // Accept unmapped requests immediately into the error responder
        for (int s = 0; s < NUM_EPS; s++) begin
            if (m_req_valid[s] && !route_ok[s] && !err_pending[s])
                m_req_ready[s] = 1'b1;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            req_burst_lock <= '0;
            for (int d = 0; d < NUM_EPS; d++) begin
                req_burst_owner[d] <= 2'd0;
                req_defer_vc0[d]   <= 8'd0;
                req_defer_vc1[d]   <= 8'd0;
                for (int v = 0; v < NUM_VCS; v++)
                    req_rr_ptr[d][v] <= 2'd0;
            end
        end else begin
            for (int d = 0; d < NUM_EPS; d++) begin
                if (s_req_valid[d] && s_req_ready[d]) begin
                    if (!s_req_burst_last[d]) begin
                        req_burst_lock[d]  <= 1'b1;
                        req_burst_owner[d] <= req_grant_src[d];
                    end else begin
                        req_burst_lock[d] <= 1'b0;
                        // Advance per-VC round-robin pointer
                        req_rr_ptr[d][req_grant_vc[d]] <=
                            2'((int'(req_grant_src[d]) + 1) % NUM_EPS);

                        // Update bounded anti-starvation deferral counters
                        if (req_grant_vc[d] == NOC_VC_MUTATOR) begin
                            req_defer_vc0[d] <= 8'd0;
                        end else if (req_has_vc[d][0]) begin
                            if (req_defer_vc0[d] < 8'hFF)
                                req_defer_vc0[d] <= req_defer_vc0[d] + 8'd1;
                        end else begin
                            req_defer_vc0[d] <= 8'd0;
                        end

                        if (req_grant_vc[d] == NOC_VC_GC) begin
                            req_defer_vc1[d] <= 8'd0;
                        end else if ((req_grant_vc[d] == NOC_VC_CTRL) && req_has_vc[d][1]) begin
                            if (req_defer_vc1[d] < 8'hFF)
                                req_defer_vc1[d] <= req_defer_vc1[d] + 8'd1;
                        end else if (!req_has_vc[d][1]) begin
                            req_defer_vc1[d] <= 8'd0;
                        end
                    end
                end else begin
                    // Clear deferral counters if lower VC is no longer waiting
                    if (!req_has_vc[d][0]) req_defer_vc0[d] <= 8'd0;
                    if (!req_has_vc[d][1]) req_defer_vc1[d] <= 8'd0;
                end
            end
        end
    end

    // ---------------------------------------------------------------
    // RESPONSE PLANE: Per-Requester 3-VC Hard-QoS + Anti-Starvation
    // ---------------------------------------------------------------
    logic [NUM_EPS-1:0] resp_burst_lock;
    logic [1:0]         resp_burst_owner [0:NUM_EPS-1];
    logic [1:0]         resp_rr_ptr      [0:NUM_EPS-1][0:NUM_VCS-1];
    logic [7:0]         resp_defer_vc0   [0:NUM_EPS-1];
    logic [7:0]         resp_defer_vc1   [0:NUM_EPS-1];

    logic [NUM_EPS-1:0] resp_grant_valid;
    logic [NUM_EPS-1:0] resp_grant_is_err;
    logic [1:0]         resp_grant_src   [0:NUM_EPS-1];
    logic [1:0]         resp_grant_vc    [0:NUM_EPS-1];
    logic [NUM_VCS-1:0] resp_has_vc      [0:NUM_EPS-1];

    always_comb begin
        logic [NUM_VCS-1:0] vc_present;
        logic [1:0]         sel_vc;
        logic               found;
        logic               is_err;
        logic [1:0]         win_d;
        int                 owner;
        int                 cand;

        vc_present = '0;
        sel_vc     = NOC_VC_MUTATOR;
        found      = 1'b0;
        is_err     = 1'b0;
        win_d      = 2'd0;
        owner      = 0;
        cand       = 0;

        for (int d = 0; d < NUM_EPS; d++)
            s_resp_ready[d] = 1'b0;

        for (int m = 0; m < NUM_EPS; m++) begin
            vc_present = '0;
            for (int d = 0; d < NUM_EPS; d++) begin
                if (s_resp_valid[d] && (s_resp_dst_ep[d] == 2'(m))) begin
                    if (s_resp_vc[d] < 2'(NUM_VCS))
                        vc_present[s_resp_vc[d]] = 1'b1;
                end
            end
            resp_has_vc[m] = vc_present;

            found  = 1'b0;
            is_err = 1'b0;
            sel_vc = NOC_VC_MUTATOR;
            win_d  = 2'd0;
            owner  = int'(resp_burst_owner[m]);

            if (resp_burst_lock[m]) begin
                if (s_resp_valid[owner] && (s_resp_dst_ep[owner] == 2'(m))) begin
                    found  = 1'b1;
                    win_d  = resp_burst_owner[m];
                    sel_vc = s_resp_vc[owner];
                end
            end else if (err_pending[m]) begin
                found  = 1'b1;
                is_err = 1'b1;
                sel_vc = err_vc[m];
            end else if (vc_present != '0) begin
                if (vc_present[0] && (resp_defer_vc0[m] >= 8'(MAX_DEFER)))
                    sel_vc = NOC_VC_MUTATOR;
                else if (vc_present[1] && (resp_defer_vc1[m] >= 8'(MAX_DEFER)))
                    sel_vc = NOC_VC_GC;
                else if (vc_present[2])
                    sel_vc = NOC_VC_CTRL;
                else if (vc_present[1])
                    sel_vc = NOC_VC_GC;
                else
                    sel_vc = NOC_VC_MUTATOR;

                for (int k = 0; k < NUM_EPS; k++) begin
                    cand = (int'(resp_rr_ptr[m][sel_vc]) + k) % NUM_EPS;
                    if (!found && s_resp_valid[cand] &&
                        (s_resp_dst_ep[cand] == 2'(m)) && (s_resp_vc[cand] == sel_vc)) begin
                        found = 1'b1;
                        win_d = 2'(cand);
                    end
                end
            end

            resp_grant_valid[m]  = found;
            resp_grant_is_err[m] = is_err;
            resp_grant_src[m]    = win_d;
            resp_grant_vc[m]     = sel_vc;

            m_resp_valid[m] = found;
            if (is_err) begin
                m_resp_vc[m]   = err_vc[m];
                m_resp_tag[m]  = err_tag[m];
                m_resp_data[m] = '0;
                m_resp_last[m] = 1'b1;
                m_resp_err[m]  = 1'b1;
            end else begin
                m_resp_vc[m]   = s_resp_vc[win_d];
                m_resp_tag[m]  = s_resp_tag[win_d];
                m_resp_data[m] = s_resp_data[win_d];
                m_resp_last[m] = s_resp_last[win_d];
                m_resp_err[m]  = s_resp_err[win_d];
                if (found)
                    s_resp_ready[win_d] = m_resp_ready[m];
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            err_pending     <= '0;
            resp_burst_lock <= '0;
            for (int m = 0; m < NUM_EPS; m++) begin
                err_vc[m]           <= NOC_VC_MUTATOR;
                err_tag[m]          <= '0;
                resp_burst_owner[m] <= 2'd0;
                resp_defer_vc0[m]   <= 8'd0;
                resp_defer_vc1[m]   <= 8'd0;
                for (int v = 0; v < NUM_VCS; v++)
                    resp_rr_ptr[m][v] <= 2'd0;
            end
        end else begin
            // Unmapped-address error capture & retirement
            for (int m = 0; m < NUM_EPS; m++) begin
                if (m_req_valid[m] && !route_ok[m] && !err_pending[m] && m_req_burst_last[m]) begin
                    err_pending[m] <= 1'b1;
                    err_vc[m]      <= m_req_vc[m];
                    err_tag[m]     <= m_req_tag[m];
                end else if (m_resp_valid[m] && m_resp_ready[m] && resp_grant_is_err[m]) begin
                    err_pending[m] <= 1'b0;
                end
            end

            // Response arbitration state updates
            for (int m = 0; m < NUM_EPS; m++) begin
                if (m_resp_valid[m] && m_resp_ready[m] && !resp_grant_is_err[m]) begin
                    if (!m_resp_last[m]) begin
                        resp_burst_lock[m]  <= 1'b1;
                        resp_burst_owner[m] <= resp_grant_src[m];
                    end else begin
                        resp_burst_lock[m] <= 1'b0;
                        resp_rr_ptr[m][resp_grant_vc[m]] <=
                            2'((int'(resp_grant_src[m]) + 1) % NUM_EPS);

                        if (resp_grant_vc[m] == NOC_VC_MUTATOR) begin
                            resp_defer_vc0[m] <= 8'd0;
                        end else if (resp_has_vc[m][0]) begin
                            if (resp_defer_vc0[m] < 8'hFF)
                                resp_defer_vc0[m] <= resp_defer_vc0[m] + 8'd1;
                        end else begin
                            resp_defer_vc0[m] <= 8'd0;
                        end

                        if (resp_grant_vc[m] == NOC_VC_GC) begin
                            resp_defer_vc1[m] <= 8'd0;
                        end else if ((resp_grant_vc[m] == NOC_VC_CTRL) && resp_has_vc[m][1]) begin
                            if (resp_defer_vc1[m] < 8'hFF)
                                resp_defer_vc1[m] <= resp_defer_vc1[m] + 8'd1;
                        end else if (!resp_has_vc[m][1]) begin
                            resp_defer_vc1[m] <= 8'd0;
                        end
                    end
                end else begin
                    if (!resp_has_vc[m][0]) resp_defer_vc0[m] <= 8'd0;
                    if (!resp_has_vc[m][1]) resp_defer_vc1[m] <= 8'd0;
                end
            end
        end
    end

    // ---------------------------------------------------------------
    // INTER-CLUSTER REMOTE MESSAGE QUEUE PLANE (EP0 <-> EP1)
    //
    // Registered 1-hop directional links carrying SEND/RECV/TRY.RECV
    // requests (VC0 for Q0/Q1/Q3, VC1 for Q2) and their acks between
    // Cluster 0 (EP0) and Cluster 1 (EP1) with zero combinational loops.
    // ---------------------------------------------------------------
    // Direction 0->1 delivers to rmq_rx[1], direction 1->0 delivers to rmq_rx[0].
    logic [1:0]      rmq_pipe_valid;
    logic [1:0]      rmq_pipe_src   [0:1];
    logic [1:0]      rmq_pipe_vc    [0:1];
    logic [1:0]      rmq_pipe_write;
    logic [XLEN-1:0] rmq_pipe_tile  [0:1];
    logic [1:0]      rmq_pipe_queue [0:1];
    logic [XLEN-1:0] rmq_pipe_wdata [0:1];
    logic [TAG_W-1:0] rmq_pipe_tag  [0:1];

    logic [1:0]      rmq_ack_pipe_valid;
    logic [1:0]      rmq_ack_pipe_ok;
    logic [1:0]      rmq_ack_pipe_noroute;
    logic [XLEN-1:0] rmq_ack_pipe_rdata [0:1];
    logic [TAG_W-1:0] rmq_ack_pipe_tag  [0:1];

    // Outbound request from cluster c targets peer cluster (1 - c)
    assign rmq_tx_ready[0] = !rmq_pipe_valid[1] || rmq_rx_ready[1];
    assign rmq_tx_ready[1] = !rmq_pipe_valid[0] || rmq_rx_ready[0];

    // Outbound ack from cluster c targets peer cluster (1 - c)
    assign rmq_ack_tx_ready[0] = !rmq_ack_pipe_valid[1] || rmq_ack_rx_ready[1];
    assign rmq_ack_tx_ready[1] = !rmq_ack_pipe_valid[0] || rmq_ack_rx_ready[0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rmq_pipe_valid     <= 2'b00;
            rmq_ack_pipe_valid <= 2'b00;
            for (int c = 0; c < 2; c++) begin
                rmq_pipe_src[c]       <= 2'd0;
                rmq_pipe_vc[c]        <= NOC_VC_MUTATOR;
                rmq_pipe_write[c]     <= 1'b0;
                rmq_pipe_tile[c]      <= '0;
                rmq_pipe_queue[c]     <= 2'd0;
                rmq_pipe_wdata[c]     <= '0;
                rmq_pipe_tag[c]       <= '0;
                rmq_ack_pipe_ok[c]    <= 1'b0;
                rmq_ack_pipe_noroute[c] <= 1'b0;
                rmq_ack_pipe_rdata[c] <= '0;
                rmq_ack_pipe_tag[c]   <= '0;
            end
        end else begin
            // Requests: src = 1 - dst
            for (int dst = 0; dst < 2; dst++) begin
                automatic int src = 1 - dst;
                if (rmq_tx_valid[src] && rmq_tx_ready[src]) begin
                    rmq_pipe_valid[dst] <= 1'b1;
                    rmq_pipe_src[dst]   <= 2'(src);
                    rmq_pipe_vc[dst]    <= rmq_tx_vc[src];
                    rmq_pipe_write[dst] <= rmq_tx_write[src];
                    rmq_pipe_tile[dst]  <= rmq_tx_tile[src];
                    rmq_pipe_queue[dst] <= rmq_tx_queue[src];
                    rmq_pipe_wdata[dst] <= rmq_tx_wdata[src];
                    rmq_pipe_tag[dst]   <= rmq_tx_tag[src];
                end else if (rmq_rx_valid[dst] && rmq_rx_ready[dst]) begin
                    rmq_pipe_valid[dst] <= 1'b0;
                end
            end

            // Acks: src = 1 - dst
            for (int dst = 0; dst < 2; dst++) begin
                automatic int src = 1 - dst;
                if (rmq_ack_tx_valid[src] && rmq_ack_tx_ready[src] &&
                    (rmq_ack_tx_dst_ep[src] == 2'(dst))) begin
                    rmq_ack_pipe_valid[dst]   <= 1'b1;
                    rmq_ack_pipe_ok[dst]      <= rmq_ack_tx_ok[src];
                    rmq_ack_pipe_noroute[dst] <= rmq_ack_tx_noroute[src];
                    rmq_ack_pipe_rdata[dst]   <= rmq_ack_tx_rdata[src];
                    rmq_ack_pipe_tag[dst]     <= rmq_ack_tx_tag[src];
                end else if (rmq_ack_rx_valid[dst] && rmq_ack_rx_ready[dst]) begin
                    rmq_ack_pipe_valid[dst]   <= 1'b0;
                end
            end
        end
    end

    for (genvar c = 0; c < 2; c++) begin : g_rmq_out
        assign rmq_rx_valid[c]       = rmq_pipe_valid[c];
        assign rmq_rx_src_ep[c]      = rmq_pipe_src[c];
        assign rmq_rx_vc[c]          = rmq_pipe_vc[c];
        assign rmq_rx_write[c]       = rmq_pipe_write[c];
        assign rmq_rx_tile[c]        = rmq_pipe_tile[c];
        assign rmq_rx_queue[c]       = rmq_pipe_queue[c];
        assign rmq_rx_wdata[c]       = rmq_pipe_wdata[c];
        assign rmq_rx_tag[c]         = rmq_pipe_tag[c];

        assign rmq_ack_rx_valid[c]   = rmq_ack_pipe_valid[c];
        assign rmq_ack_rx_ok[c]      = rmq_ack_pipe_ok[c];
        assign rmq_ack_rx_noroute[c] = rmq_ack_pipe_noroute[c];
        assign rmq_ack_rx_rdata[c]   = rmq_ack_pipe_rdata[c];
        assign rmq_ack_rx_tag[c]     = rmq_ack_pipe_tag[c];
    end

endmodule
