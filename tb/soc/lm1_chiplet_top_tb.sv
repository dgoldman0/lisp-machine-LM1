// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 2-Cluster NoC & Chiplet Top-Level Verilator Testbench
//
// Instantiates lm1_chiplet_top in compact simulation geometry
// (NUM_CLUSTERS=2, TILES_PER_CLUSTER=2 -> 4 tiles: Cluster 0 = tiles 0..1,
// Cluster 1 = tiles 2..3; TILE_MEM_LOG2=12, CLUSTER_MEM_LOG2=12,
// LPDDR_MEM_LOG2=14) wired to a behavioral EP2 LPDDR4X/5 responder and a
// behavioral EP3 MegaPad host-link responder.
//
// End-to-end verification scenarios:
//   1. Sideband identity in reset, boot fetch over lm1_link_boot into
//      Cluster 0 shared SRAM (0x0002_1000_0000), inbound/outbound MegaPad
//      doorbell round-trip on Cluster 0 Tile 0 Q0/Q1 (dropping non-fixnum
//      and out-of-range words), and TACC.STORE into Cluster 1 lent SRAM.
//   2. Cross-cluster SEND/RECV across lm1_noc (VC0 Q0/Q3 & VC1 Q2) plus
//      TRAP_NO_ROUTE for tile >= TOTAL_TILES (tile 4).
//   3. Cross-cluster & multi-home memory/atomics across EP0 (Cluster 0),
//      EP1 (Cluster 1), EP2 (Private LPDDR), and EP3 (MegaPad lent memory),
//      including narrow byte/half/word stores (STB/STH/STW) and racing
//      cross-cluster FAA + CAS.TAGGED.
//   4. 64-byte (8-beat) GC movement-engine burst copy (ENQ.COPY +
//      POLL.ENGINE + AWAIT.ENGINE) from Cluster 0 SRAM to EP2 LPDDR over
//      NoC VC1, PLUS dedicated 3-VC Hard-QoS priority (VC2 > VC1 > VC0),
//      bounded anti-starvation under continuous flood, and burst-lock tests
//      on lm1_noc.
// ============================================================================
module lm1_chiplet_top_tb;
    import lm1_pkg::*;

    localparam int TILES_PER_CLUSTER = 2;
    localparam int TILE_MEM_LOG2     = 12;   // 32 KiB / tile
    localparam int CLUSTER_MEM_LOG2  = 12;   // 32 KiB / cluster
    localparam int LPDDR_MEM_LOG2    = 14;   // 128 KiB behavioral LPDDR
    localparam int NOC_MAX_DEFER     = 8;
    localparam int MAX_CYCLES        = 250000;

    localparam logic [XLEN-1:0] HALT_WORD = 64'hFC00_0000_FC00_0000;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic por_n = 1'b0;

    int pass_count = 0;
    int fail_count = 0;
    task automatic check(input string label, input logic cond);
        if (cond) begin
            pass_count++;
            $display("  PASS: %s", label);
        end else begin
            fail_count++;
            $display("  FAIL: %s", label);
        end
    endtask

    // ---------------------------------------------------------------
    // DUT: lm1_chiplet_top (2 clusters × 2 tiles = 4 tiles)
    // ---------------------------------------------------------------
    logic        lk_rq_valid, lk_rq_ready, lk_rq_wen, lk_rq_cancel;
    logic [63:0] lk_rq_addr, lk_rq_wdata;
    logic [1:0]  lk_rq_size;
    logic [7:0]  lk_rq_len;
    logic        lk_rs_valid, lk_rs_ready, lk_rs_last;
    logic [63:0] lk_rs_rdata;
    logic [1:0]  lk_rs_code;

    logic         lk_wq_valid = 1'b0, lk_wq_ready, lk_wq_cancel = 1'b0;
    logic [63:0]  lk_wq_addr  = 64'd0;
    logic [511:0] lk_wq_data  = '0;
    logic [7:0]   lk_wq_len   = 8'd0, lk_wq_zeros = 8'd0;
    logic         lk_wa_valid, lk_wa_ready = 1'b1;
    logic [1:0]   lk_wa_code;

    logic        lk_dbt_valid = 1'b0, lk_dbt_ready;
    logic [7:0]  lk_dbt_src   = 8'd0;
    logic        lk_dbr_valid, lk_dbr_ready = 1'b1;
    logic [7:0]  lk_dbr_dst;

    logic        sb_present, sb_rst_n = 1'b0, sb_stop_req = 1'b0;
    logic        sb_stopped, sb_ready;
    logic        sb_id_req = 1'b0, sb_id_ack;
    logic [7:0]  sb_id_index = 8'd0;
    logic [63:0] sb_id_data;
    logic [63:0] sb_boot_addr = 64'h0000_0000_0010_0000;
    logic [63:0] sb_boot_len  = 64'd128;  // 16 words = 2 × 64B bursts
    logic [63:0] sb_boot_arg  = 64'h0000_0000_0010_F000;

    logic                 lpddr_req_valid, lpddr_req_ready;
    logic [1:0]           lpddr_req_src_ep, lpddr_req_vc;
    mem_op_t              lpddr_req_op;
    logic [XLEN-1:0]     lpddr_req_addr, lpddr_req_wdata, lpddr_req_cmp;
    logic [XLEN/8-1:0]   lpddr_req_be;
    logic [3:0]           lpddr_req_burst_len;
    logic                 lpddr_req_burst_last;
    logic [7:0]           lpddr_req_tag;

    logic                 lpddr_resp_valid, lpddr_resp_ready;
    logic [1:0]           lpddr_resp_dst_ep, lpddr_resp_vc;
    logic [7:0]           lpddr_resp_tag;
    logic [XLEN-1:0]     lpddr_resp_data;
    logic                 lpddr_resp_last, lpddr_resp_err;

    logic        core_rst_n, boot_done, boot_failed, stop_req;
    logic [63:0] boot_addr, boot_len, boot_arg;
    logic        runtime_ready = 1'b0, runtime_stopped = 1'b0;

    logic        lend_valid = 1'b0, lend_ready, lend_write = 1'b0;
    logic [7:0]  lend_index = 8'd0, lend_ranges;
    logic [63:0] lend_base  = 64'd0, lend_limit = 64'd0;

    logic [TILES_PER_CLUSTER-1:0] c0_tile_halted, c1_tile_halted;
    logic [TILES_PER_CLUSTER-1:0] c0_ext_en = '0, c0_ext_we = '0;
    logic [TILE_MEM_LOG2-1:0]     c0_ext_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]             c0_ext_wdata [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]             c0_ext_rdata [0:TILES_PER_CLUSTER-1];
    logic [REG_IDX_W-1:0]        c0_dbg_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]             c0_dbg_data  [0:TILES_PER_CLUSTER-1];

    logic [TILES_PER_CLUSTER-1:0] c1_ext_en = '0, c1_ext_we = '0;
    logic [TILE_MEM_LOG2-1:0]     c1_ext_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]             c1_ext_wdata [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]             c1_ext_rdata [0:TILES_PER_CLUSTER-1];
    logic [REG_IDX_W-1:0]        c1_dbg_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]             c1_dbg_data  [0:TILES_PER_CLUSTER-1];

    lm1_chiplet_top #(
        .NUM_CLUSTERS      (2),
        .TILES_PER_CLUSTER (TILES_PER_CLUSTER),
        .TILE_MEM_LOG2     (TILE_MEM_LOG2),
        .CLUSTER_MEM_LOG2  (CLUSTER_MEM_LOG2),
        .LPDDR_MEM_LOG2    (LPDDR_MEM_LOG2),
        .XBAR_LATENCY      (4),
        .NOC_MAX_DEFER     (NOC_MAX_DEFER)
    ) u_dut (
        .clk                  (clk),
        .por_n                (por_n),
        .lk_rq_valid          (lk_rq_valid),
        .lk_rq_ready          (lk_rq_ready),
        .lk_rq_addr           (lk_rq_addr),
        .lk_rq_wdata          (lk_rq_wdata),
        .lk_rq_wen            (lk_rq_wen),
        .lk_rq_size           (lk_rq_size),
        .lk_rq_len            (lk_rq_len),
        .lk_rq_cancel         (lk_rq_cancel),
        .lk_rs_valid          (lk_rs_valid),
        .lk_rs_ready          (lk_rs_ready),
        .lk_rs_rdata          (lk_rs_rdata),
        .lk_rs_code           (lk_rs_code),
        .lk_rs_last           (lk_rs_last),
        .lk_wq_valid          (lk_wq_valid),
        .lk_wq_ready          (lk_wq_ready),
        .lk_wq_addr           (lk_wq_addr),
        .lk_wq_data           (lk_wq_data),
        .lk_wq_len            (lk_wq_len),
        .lk_wq_zeros          (lk_wq_zeros),
        .lk_wq_cancel         (lk_wq_cancel),
        .lk_wa_valid          (lk_wa_valid),
        .lk_wa_ready          (lk_wa_ready),
        .lk_wa_code           (lk_wa_code),
        .lk_dbt_valid         (lk_dbt_valid),
        .lk_dbt_ready         (lk_dbt_ready),
        .lk_dbt_src           (lk_dbt_src),
        .lk_dbr_valid         (lk_dbr_valid),
        .lk_dbr_ready         (lk_dbr_ready),
        .lk_dbr_dst           (lk_dbr_dst),
        .sb_present           (sb_present),
        .sb_rst_n             (sb_rst_n),
        .sb_stop_req          (sb_stop_req),
        .sb_stopped           (sb_stopped),
        .sb_ready             (sb_ready),
        .sb_id_req            (sb_id_req),
        .sb_id_index          (sb_id_index),
        .sb_id_ack            (sb_id_ack),
        .sb_id_data           (sb_id_data),
        .sb_boot_addr         (sb_boot_addr),
        .sb_boot_len          (sb_boot_len),
        .sb_boot_arg          (sb_boot_arg),
        .lpddr_req_valid      (lpddr_req_valid),
        .lpddr_req_ready      (lpddr_req_ready),
        .lpddr_req_src_ep     (lpddr_req_src_ep),
        .lpddr_req_vc         (lpddr_req_vc),
        .lpddr_req_op         (lpddr_req_op),
        .lpddr_req_addr       (lpddr_req_addr),
        .lpddr_req_wdata      (lpddr_req_wdata),
        .lpddr_req_cmp        (lpddr_req_cmp),
        .lpddr_req_be         (lpddr_req_be),
        .lpddr_req_burst_len  (lpddr_req_burst_len),
        .lpddr_req_burst_last (lpddr_req_burst_last),
        .lpddr_req_tag        (lpddr_req_tag),
        .lpddr_resp_valid     (lpddr_resp_valid),
        .lpddr_resp_ready     (lpddr_resp_ready),
        .lpddr_resp_dst_ep    (lpddr_resp_dst_ep),
        .lpddr_resp_vc        (lpddr_resp_vc),
        .lpddr_resp_tag       (lpddr_resp_tag),
        .lpddr_resp_data      (lpddr_resp_data),
        .lpddr_resp_last      (lpddr_resp_last),
        .lpddr_resp_err       (lpddr_resp_err),
        .core_rst_n           (core_rst_n),
        .boot_done            (boot_done),
        .boot_failed          (boot_failed),
        .stop_req             (stop_req),
        .boot_addr            (boot_addr),
        .boot_len             (boot_len),
        .boot_arg             (boot_arg),
        .runtime_ready        (runtime_ready),
        .runtime_stopped      (runtime_stopped),
        .lend_valid           (lend_valid),
        .lend_ready           (lend_ready),
        .lend_index           (lend_index),
        .lend_base            (lend_base),
        .lend_limit           (lend_limit),
        .lend_write           (lend_write),
        .lend_ranges          (lend_ranges),
        .c0_tile_halted       (c0_tile_halted),
        .c1_tile_halted       (c1_tile_halted),
        .c0_ext_mem_en        (c0_ext_en),
        .c0_ext_mem_we        (c0_ext_we),
        .c0_ext_mem_addr      (c0_ext_addr),
        .c0_ext_mem_wdata     (c0_ext_wdata),
        .c0_ext_mem_rdata     (c0_ext_rdata),
        .c0_dbg_reg_addr      (c0_dbg_addr),
        .c0_dbg_reg_data      (c0_dbg_data),
        .c1_ext_mem_en        (c1_ext_en),
        .c1_ext_mem_we        (c1_ext_we),
        .c1_ext_mem_addr      (c1_ext_addr),
        .c1_ext_mem_wdata     (c1_ext_wdata),
        .c1_ext_mem_rdata     (c1_ext_rdata),
        .c1_dbg_reg_addr      (c1_dbg_addr),
        .c1_dbg_reg_data      (c1_dbg_data)
    );

    // ---------------------------------------------------------------
    // Behavioral EP2 Private LPDDR4X/5 Responder (128 KiB, 64B bursts)
    // ---------------------------------------------------------------
    localparam int LPDDR_WORDS = 1 << LPDDR_MEM_LOG2;
    logic [XLEN-1:0] lpddr_mem [0:LPDDR_WORDS-1];

    typedef enum logic [1:0] {
        LP_IDLE,
        LP_DELAY,
        LP_RESP
    } lp_state_t;

    lp_state_t    lp_st;
    logic [3:0]   lp_cnt;
    logic [1:0]   lp_dst_ep, lp_vc;
    logic [7:0]   lp_tag;
    logic [63:0]  lp_data;
    logic         lp_last, lp_err;
    logic         lp_in_wr_burst;
    int           lp_burst8_writes = 0;
    int           lp_vc1_burst8_beats = 0;
    int           lp_vc1_burst8_ok = 0;

    assign lpddr_req_ready = (lp_st == LP_IDLE);
    assign lpddr_resp_valid  = (lp_st == LP_RESP);
    assign lpddr_resp_dst_ep = lp_dst_ep;
    assign lpddr_resp_vc     = lp_vc;
    assign lpddr_resp_tag    = lp_tag;
    assign lpddr_resp_data   = lp_data;
    assign lpddr_resp_last   = lp_last;
    assign lpddr_resp_err    = lp_err;

    always_ff @(posedge clk) begin
        if (!por_n) begin
            lp_st               <= LP_IDLE;
            lp_cnt              <= 4'd0;
            lp_dst_ep           <= 2'd0;
            lp_vc               <= 2'd0;
            lp_tag              <= 8'd0;
            lp_data             <= 64'd0;
            lp_last             <= 1'b1;
            lp_err              <= 1'b0;
            lp_in_wr_burst      <= 1'b0;
            lp_burst8_writes    <= 0;
            lp_vc1_burst8_beats <= 0;
            lp_vc1_burst8_ok    <= 0;
        end else begin
            case (lp_st)
            LP_IDLE: begin
                if (lpddr_req_valid && lpddr_req_ready) begin
                    automatic logic [LPDDR_MEM_LOG2-1:0] widx =
                        lpddr_req_addr[LPDDR_MEM_LOG2+2:3];
                    automatic logic [XLEN-1:0] cur_w = lpddr_mem[widx];
                    lp_dst_ep <= lpddr_req_src_ep;
                    lp_vc     <= lpddr_req_vc;
                    lp_tag    <= lpddr_req_tag;
                    lp_last   <= 1'b1;
                    lp_err    <= 1'b0;

                    if (lpddr_req_op == MEM_READ) begin
                        lp_data <= cur_w;
                        lp_cnt  <= 4'd3;
                        lp_st   <= LP_DELAY;
                    end else if (lpddr_req_op == MEM_WRITE) begin
                        for (int b = 0; b < 8; b++) begin
                            if (lpddr_req_be[b])
                                lpddr_mem[widx][b*8 +: 8] <= lpddr_req_wdata[b*8 +: 8];
                        end
                        if (lpddr_req_vc == NOC_VC_GC && lpddr_req_burst_len == 4'd8) begin
                            lp_vc1_burst8_beats <= lp_vc1_burst8_beats + 1;
                            if (lpddr_req_burst_last) begin
                                lp_burst8_writes <= lp_burst8_writes + 1;
                                if (lp_vc1_burst8_beats == 7)
                                    lp_vc1_burst8_ok <= lp_vc1_burst8_ok + 1;
                                lp_vc1_burst8_beats <= 0;
                            end
                        end
                        if (lpddr_req_burst_last) begin
                            lp_data <= 64'd0;
                            lp_cnt  <= 4'd5; // multi-cycle LPDDR write home-ack latency
                            lp_st   <= LP_DELAY;
                        end
                    end else begin
                        // MEM_CAS or MEM_FAA
                        lp_data <= cur_w;
                        if (atomic_stores(lpddr_req_op, cur_w, lpddr_req_wdata, lpddr_req_cmp))
                            lpddr_mem[widx] <= atomic_value(lpddr_req_op, cur_w, lpddr_req_wdata);
                        lp_cnt  <= 4'd3;
                        lp_st   <= LP_DELAY;
                    end
                end
            end

            LP_DELAY: begin
                if (lp_cnt == 4'd0)
                    lp_st <= LP_RESP;
                else
                    lp_cnt <= lp_cnt - 4'd1;
            end

            LP_RESP: begin
                if (lpddr_resp_ready)
                    lp_st <= LP_IDLE;
            end

            default: lp_st <= LP_IDLE;
            endcase
        end
    end

    // ---------------------------------------------------------------
    // Behavioral EP3 MegaPad Host-Link Responder (0x0010_0000 .. +64 KiB)
    // ---------------------------------------------------------------
    localparam logic [63:0] MP_EXT_BASE = 64'h0000_0000_0010_0000;
    localparam int          MP_WORDS    = 8192; // 64 KiB
    logic [63:0] mp_mem [0:MP_WORDS-1];

    typedef enum logic [1:0] {
        MP_IDLE,
        MP_RD_BURST,
        MP_WR_BURST,
        MP_WR_ACK
    } mp_state_t;

    mp_state_t   mp_st;
    logic [63:0] mp_addr;
    logic [7:0]  mp_rem;
    logic [1:0]  mp_size;
    int          mp_boot_bursts = 0;

    // Track outbound doorbells received from Cluster 0 Tile 0 Q1
    logic [7:0]  dbr_log [0:15];
    int          dbr_count = 0;

    assign lk_rq_ready = (mp_st == MP_IDLE) || (mp_st == MP_WR_BURST);
    assign lk_rs_valid = (mp_st == MP_RD_BURST) || (mp_st == MP_WR_ACK);
    assign lk_rs_code  = 2'd0; // LK_OK
    assign lk_rs_last  = (mp_st == MP_WR_ACK) || (mp_st == MP_RD_BURST && mp_rem == 8'd0);
    assign lk_rs_rdata = (mp_st == MP_RD_BURST)
                       ? mp_mem[(mp_addr - MP_EXT_BASE) >> 3]
                       : 64'd0;

    task automatic mp_apply_write(
        input logic [63:0] addr,
        input logic [1:0]  sz,
        input logic [63:0] wdata
    );
        automatic logic [12:0] wi  = 13'((addr - MP_EXT_BASE) >> 3);
        automatic logic [2:0]  bo  = addr[2:0];
        case (sz)
            2'd0: mp_mem[wi][bo*8 +: 8]                <= wdata[7:0];
            2'd1: mp_mem[wi][{bo[2:1], 1'b0}*8 +: 16]  <= wdata[15:0];
            2'd2: mp_mem[wi][{bo[2], 2'b00}*8 +: 32]   <= wdata[31:0];
            default: mp_mem[wi]                        <= wdata;
        endcase
    endtask

    always_ff @(posedge clk) begin
        if (!por_n) begin
            mp_st          <= MP_IDLE;
            mp_addr        <= 64'd0;
            mp_rem         <= 8'd0;
            mp_size        <= 2'd3;
            mp_boot_bursts <= 0;
            dbr_count      <= 0;
        end else begin
            // Record outbound doorbells
            if (lk_dbr_valid && lk_dbr_ready && dbr_count < 16) begin
                dbr_log[dbr_count] <= lk_dbr_dst;
                dbr_count          <= dbr_count + 1;
            end

            case (mp_st)
            MP_IDLE: begin
                if (lk_rq_valid && lk_rq_ready) begin
                    mp_addr <= lk_rq_addr;
                    mp_rem  <= lk_rq_len;
                    mp_size <= lk_rq_size;
                    if (!lk_rq_wen) begin
                        if (!boot_done && lk_rq_len == 8'd7)
                            mp_boot_bursts <= mp_boot_bursts + 1;
                        mp_st <= MP_RD_BURST;
                    end else begin
                        mp_apply_write(lk_rq_addr, lk_rq_size, lk_rq_wdata);
                        if (lk_rq_len == 8'd0)
                            mp_st <= MP_WR_ACK;
                        else begin
                            mp_addr <= lk_rq_addr + 64'd8;
                            mp_rem  <= lk_rq_len - 8'd1;
                            mp_st   <= MP_WR_BURST;
                        end
                    end
                end
            end

            MP_RD_BURST: begin
                if (lk_rs_ready) begin
                    if (mp_rem == 8'd0) begin
                        mp_st <= MP_IDLE;
                    end else begin
                        mp_addr <= mp_addr + 64'd8;
                        mp_rem  <= mp_rem - 8'd1;
                    end
                end
            end

            MP_WR_BURST: begin
                if (lk_rq_valid) begin
                    mp_apply_write(mp_addr, 2'd3, lk_rq_wdata);
                    mp_addr <= mp_addr + 64'd8;
                    if (mp_rem == 8'd0)
                        mp_st <= MP_WR_ACK;
                    else
                        mp_rem <= mp_rem - 8'd1;
                end
            end

            MP_WR_ACK: begin
                if (lk_rs_ready)
                    mp_st <= MP_IDLE;
            end

            default: mp_st <= MP_IDLE;
            endcase
        end
    end

    // ---------------------------------------------------------------
    // Dedicated 3-VC Hard-QoS, Anti-Starvation & Burst-Lock Fixture
    // (tests the exact lm1_noc module directly under controlled contention)
    // Driven via scalar/packed TB regs + continuous assigns so Verilator
    // --timing coroutines always propagate updates across unpacked array ports.
    // ---------------------------------------------------------------
    logic              q_rst_n = 1'b0;
    logic [3:0]        q_m_req_valid = '0, q_m_req_ready;
    logic [1:0]        q_vc0 = 2'd0, q_vc1 = 2'd1, q_vc3 = 2'd2;
    logic [XLEN-1:0]   q_addr0 = ADDR_LPDDR_BASE, q_addr1 = ADDR_LPDDR_BASE, q_addr3 = ADDR_LPDDR_BASE;
    logic [XLEN-1:0]   q_wdata0 = 64'd0;
    logic [3:0]        q_blen0 = 4'd1, q_blen3 = 4'd1;
    logic [3:0]        q_m_req_burst_last = 4'hF;

    logic [1:0]        q_m_req_vc         [0:3];
    mem_op_t           q_m_req_op         [0:3];
    logic [XLEN-1:0]   q_m_req_addr       [0:3];
    logic [XLEN-1:0]   q_m_req_wdata      [0:3];
    logic [XLEN-1:0]   q_m_req_cmp        [0:3];
    logic [XLEN/8-1:0] q_m_req_be         [0:3];
    logic [3:0]        q_m_req_burst_len  [0:3];
    logic [7:0]        q_m_req_tag        [0:3];

    assign q_m_req_vc[0] = q_vc0;        assign q_m_req_vc[1] = q_vc1;
    assign q_m_req_vc[2] = 2'd0;         assign q_m_req_vc[3] = q_vc3;
    assign q_m_req_op[0] = MEM_WRITE;    assign q_m_req_op[1] = MEM_WRITE;
    assign q_m_req_op[2] = MEM_WRITE;    assign q_m_req_op[3] = MEM_WRITE;
    assign q_m_req_addr[0] = q_addr0;    assign q_m_req_addr[1] = q_addr1;
    assign q_m_req_addr[2] = ADDR_LPDDR_BASE; assign q_m_req_addr[3] = q_addr3;
    assign q_m_req_wdata[0] = q_wdata0;  assign q_m_req_wdata[1] = 64'd1;
    assign q_m_req_wdata[2] = 64'd2;     assign q_m_req_wdata[3] = 64'd3;
    assign q_m_req_cmp[0] = '0;          assign q_m_req_cmp[1] = '0;
    assign q_m_req_cmp[2] = '0;          assign q_m_req_cmp[3] = '0;
    assign q_m_req_be[0] = 8'hFF;        assign q_m_req_be[1] = 8'hFF;
    assign q_m_req_be[2] = 8'hFF;        assign q_m_req_be[3] = 8'hFF;
    assign q_m_req_burst_len[0] = q_blen0; assign q_m_req_burst_len[1] = 4'd1;
    assign q_m_req_burst_len[2] = 4'd1;    assign q_m_req_burst_len[3] = q_blen3;
    assign q_m_req_tag[0] = 8'd0;        assign q_m_req_tag[1] = 8'd1;
    assign q_m_req_tag[2] = 8'd2;        assign q_m_req_tag[3] = 8'd3;

    logic [3:0]        q_m_resp_valid, q_m_resp_ready = 4'hF;
    logic [1:0]        q_m_resp_vc        [0:3];
    logic [7:0]        q_m_resp_tag       [0:3];
    logic [XLEN-1:0]   q_m_resp_data      [0:3];
    logic [3:0]        q_m_resp_last, q_m_resp_err;

    logic [3:0]        q_s_req_valid, q_s_req_ready = 4'hF;
    logic [1:0]        q_s_req_src_ep     [0:3];
    logic [1:0]        q_s_req_vc         [0:3];
    mem_op_t           q_s_req_op         [0:3];
    logic [XLEN-1:0]   q_s_req_addr       [0:3];
    logic [XLEN-1:0]   q_s_req_wdata      [0:3];
    logic [XLEN-1:0]   q_s_req_cmp        [0:3];
    logic [XLEN/8-1:0] q_s_req_be         [0:3];
    logic [3:0]        q_s_req_burst_len  [0:3];
    logic [3:0]        q_s_req_burst_last;
    logic [7:0]        q_s_req_tag        [0:3];

    logic [3:0]        q_s_resp_valid = '0, q_s_resp_ready;
    logic [1:0]        q_s_resp_dst_ep    [0:3];
    logic [1:0]        q_s_resp_vc        [0:3];
    logic [7:0]        q_s_resp_tag       [0:3];
    logic [XLEN-1:0]   q_s_resp_data      [0:3];
    logic [3:0]        q_s_resp_last = 4'hF, q_s_resp_err = '0;

    logic [1:0]        q_rmq_z2 [0:1];
    logic [XLEN-1:0]   q_rmq_zx [0:1];
    logic [7:0]        q_rmq_zt [0:1];

    generate
        for (genvar qi = 0; qi < 4; qi++) begin : g_qos_resp_tie
            assign q_s_resp_dst_ep[qi] = 2'd0;
            assign q_s_resp_vc[qi]     = 2'd0;
            assign q_s_resp_tag[qi]    = 8'd0;
            assign q_s_resp_data[qi]   = '0;
        end
        for (genvar qr = 0; qr < 2; qr++) begin : g_qos_rmq_tie
            assign q_rmq_z2[qr] = 2'd0;
            assign q_rmq_zx[qr] = '0;
            assign q_rmq_zt[qr] = 8'd0;
        end
    endgenerate

    lm1_noc #(
        .NUM_EPS           (4),
        .NUM_VCS           (3),
        .TILES_PER_CLUSTER (TILES_PER_CLUSTER),
        .MAX_DEFER         (NOC_MAX_DEFER),
        .TAG_W             (8)
    ) u_noc_qos (
        .clk               (clk),
        .rst_n             (q_rst_n),
        .m_req_valid       (q_m_req_valid),
        .m_req_ready       (q_m_req_ready),
        .m_req_vc          (q_m_req_vc),
        .m_req_op          (q_m_req_op),
        .m_req_addr        (q_m_req_addr),
        .m_req_wdata       (q_m_req_wdata),
        .m_req_cmp         (q_m_req_cmp),
        .m_req_be          (q_m_req_be),
        .m_req_burst_len   (q_m_req_burst_len),
        .m_req_burst_last  (q_m_req_burst_last),
        .m_req_tag         (q_m_req_tag),
        .m_resp_valid      (q_m_resp_valid),
        .m_resp_ready      (q_m_resp_ready),
        .m_resp_vc         (q_m_resp_vc),
        .m_resp_tag        (q_m_resp_tag),
        .m_resp_data       (q_m_resp_data),
        .m_resp_last       (q_m_resp_last),
        .m_resp_err        (q_m_resp_err),
        .s_req_valid       (q_s_req_valid),
        .s_req_ready       (q_s_req_ready),
        .s_req_src_ep      (q_s_req_src_ep),
        .s_req_vc          (q_s_req_vc),
        .s_req_op          (q_s_req_op),
        .s_req_addr        (q_s_req_addr),
        .s_req_wdata       (q_s_req_wdata),
        .s_req_cmp         (q_s_req_cmp),
        .s_req_be          (q_s_req_be),
        .s_req_burst_len   (q_s_req_burst_len),
        .s_req_burst_last  (q_s_req_burst_last),
        .s_req_tag         (q_s_req_tag),
        .s_resp_valid      (q_s_resp_valid),
        .s_resp_ready      (q_s_resp_ready),
        .s_resp_dst_ep     (q_s_resp_dst_ep),
        .s_resp_vc         (q_s_resp_vc),
        .s_resp_tag        (q_s_resp_tag),
        .s_resp_data       (q_s_resp_data),
        .s_resp_last       (q_s_resp_last),
        .s_resp_err        (q_s_resp_err),
        .rmq_tx_valid      (2'b00),
        .rmq_tx_ready      (),
        .rmq_tx_vc         (q_rmq_z2),
        .rmq_tx_write      (2'b00),
        .rmq_tx_tile       (q_rmq_zx),
        .rmq_tx_queue      (q_rmq_z2),
        .rmq_tx_wdata      (q_rmq_zx),
        .rmq_tx_tag        (q_rmq_zt),
        .rmq_rx_valid      (),
        .rmq_rx_ready      (2'b11),
        .rmq_rx_src_ep     (),
        .rmq_rx_vc         (),
        .rmq_rx_write      (),
        .rmq_rx_tile       (),
        .rmq_rx_queue      (),
        .rmq_rx_wdata      (),
        .rmq_rx_tag        (),
        .rmq_ack_tx_valid  (2'b00),
        .rmq_ack_tx_ready  (),
        .rmq_ack_tx_dst_ep (q_rmq_z2),
        .rmq_ack_tx_ok     (2'b00),
        .rmq_ack_tx_noroute(2'b00),
        .rmq_ack_tx_rdata  (q_rmq_zx),
        .rmq_ack_tx_tag    (q_rmq_zt),
        .rmq_ack_rx_valid  (),
        .rmq_ack_rx_ready  (2'b11),
        .rmq_ack_rx_ok     (),
        .rmq_ack_rx_noroute(),
        .rmq_ack_rx_rdata  (),
        .rmq_ack_rx_tag    ()
    );

    // ---------------------------------------------------------------
    // Instruction encoding helpers & per-tile program images
    // ---------------------------------------------------------------
    function automatic logic [31:0] enc_r(
        input opcode_t op, input int rd, input int rs1, input int rs2, input int fn
    );
        return {op, 5'(rd), 5'(rs1), 5'(rs2), 5'(fn), 6'd0};
    endfunction

    function automatic logic [31:0] enc_i(
        input opcode_t op, input int rd, input int rs1, input int imm16
    );
        return {op, 5'(rd), 5'(rs1), 16'(imm16)};
    endfunction

    function automatic logic [31:0] enc_s(
        input opcode_t op, input int rs, input int rt, input int fld
    );
        return {op, 5'(rs), 5'(rt), 5'(fld), 11'd0};
    endfunction

    function automatic logic [31:0] enc_b(
        input opcode_t op, input int rs1, input int cond, input int off16
    );
        return {op, 5'(rs1), 5'(cond), 16'(off16)};
    endfunction

    function automatic logic [31:0] enc_x(input opcode_t op, input int raw26);
        return {op, 26'(raw26)};
    endfunction

    function automatic int qdesc(input int tile, input int q);
        return (tile * 4 + q) << 1; // fixnum(tile*4 + q)
    endfunction

    localparam int TILE_WORDS = 1 << TILE_MEM_LOG2;
    logic [63:0] img [0:3][0:TILE_WORDS-1];

    task automatic put_u32(input int tile, input int byte_addr, input logic [31:0] insn);
        automatic int wi = byte_addr >> 3;
        if (byte_addr[2])
            img[tile][wi][63:32] = insn;
        else
            img[tile][wi][31:0]  = insn;
    endtask

    task automatic put_u64(input int tile, input int byte_addr, input logic [63:0] val);
        img[tile][byte_addr >> 3] = val;
    endtask

    // Build all 4 tile programs
    task automatic build_programs();
        int pc;
        for (int t = 0; t < 4; t++)
            for (int i = 0; i < TILE_WORDS; i++)
                img[t][i] = 64'd0;

        // ===========================================================
        // CLUSTER 0, TILE 0 (Global Tile ID 0)
        // ===========================================================
        // Constant pool at 0x1000
        put_u64(0, 16'h1000, ADDR_CL0_SRAM_BASE);                     // +0x00: Cl0 SRAM
        put_u64(0, 16'h1008, ADDR_CL1_SRAM_BASE);                     // +0x08: Cl1 SRAM (EP1)
        put_u64(0, 16'h1010, ADDR_LPDDR_BASE);                        // +0x10: LPDDR (EP2)
        put_u64(0, 16'h1018, 64'h0000_0000_0010_2000);                // +0x18: MegaPad lent (EP3)
        put_u64(0, 16'h1020, ADDR_CL0_SRAM_BASE + 64'h0400);          // +0x20: GC copy src (64B aligned)
        put_u64(0, 16'h1028, ADDR_LPDDR_BASE    + 64'h0400);          // +0x28: GC copy dst (64B aligned)
        put_u64(0, 16'h1030, 64'h1122_3344_5566_7788);                // +0x30: 64-bit pattern
        put_u64(0, 16'h1038, make_header(HDR_VECTOR, 16'd7, 32'hAB)); // +0x38: 8-word vector header
        put_u64(0, 16'h1040, 64'h0000_0000_CAFE_BABE);                // +0x40: STW value 1
        put_u64(0, 16'h1048, 64'h0000_0000_DEAD_C0DE);                // +0x48: STW value 2

        // Trap table at 0x5000: TRAP_NO_ROUTE (0x32) -> handler at 0x0800
        put_u64(0, 16'h5000 + 16'h32 * 8, 64'h0800);

        // Trap handler at 0x0800: r22 = cause, r20 += 1, ERET.NEXT
        pc = 16'h0800;
        put_u32(0, pc, enc_i(OP_SYS_INFO, 22, SYS_TRAP_CAUSE, 0)); pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 1));                    pc += 4;
        put_u32(0, pc, enc_r(OP_ARITH_RAW, 20, 20, 23, FUNC_ADD)); pc += 4;
        put_u32(0, pc, enc_r(OP_ERET, 0, 0, 0, FUNC_ERET_NEXT));   pc += 4;

        // Tile 0 main at 0x0000
        pc = 0;
        // Setup trap table (CTL_TRAP_TABLE = 0) and base pool ptr r30 = 0x1000
        put_u32(0, pc, enc_i(OP_LI, 30, 0, 16'h1000));             pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 24, 0, 16'h5000));             pc += 4;
        put_u32(0, pc, enc_i(OP_CTL_WR, 24, 0, CTL_TRAP_TABLE));   pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 20, 0, 0));                    pc += 4;

        // Load address bases into r25=Cl0, r26=Cl1, r27=LPDDR, r28=MegaPad, r29=pattern
        put_u32(0, pc, enc_i(OP_LDR, 25, 30, 16'h00));             pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 26, 30, 16'h08));             pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 27, 30, 16'h10));             pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 28, 30, 16'h18));             pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 29, 30, 16'h30));             pc += 4;

        // --- 1. Read boot image words 0 and 15 from Cluster 0 SRAM ---
        put_u32(0, pc, enc_i(OP_LDR, 1, 25, 0));                   pc += 4; // r1 = boot[0]
        put_u32(0, pc, enc_i(OP_LDR, 2, 25, 120));                 pc += 4; // r2 = boot[15]

        // --- 2. MegaPad doorbell round-trip on Q0 (in) / Q1 (out) ---
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 0)));          pc += 4;
        put_u32(0, pc, enc_i(OP_RECV, 3, 24, 0));                  pc += 4; // r3 = tag_fixnum(42)
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 1)));          pc += 4;
        // Send invalid words to Q1 (must be dropped by outbound doorbell adapter)
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h0005));             pc += 4; // VAL_NIL (non-fixnum)
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                 pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 300 << 1));             pc += 4; // out-of-range (>255)
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                 pc += 4;
        // Send valid reply fixnum(43) to Q1 -> rings MegaPad participant 43
        put_u32(0, pc, enc_i(OP_ADD_FIX_IMM, 4, 3, 2));            pc += 4; // r4 = tag_fixnum(43)
        put_u32(0, pc, enc_s(OP_SEND, 24, 4, 0));                  pc += 4;

        // --- 3. Cross-cluster messaging (Cluster 0 Tile 0 <-> Cluster 1 Tile 2) ---
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(2, 0)));          pc += 4; // Tile 2 Q0 (VC0)
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 100 << 1));             pc += 4;
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                 pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(2, 2)));          pc += 4; // Tile 2 Q2 (VC1 GC)
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 250 << 1));             pc += 4;
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                 pc += 4;
        // Wait for Tile 2's sum reply on Tile 0 Q3
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 3)));          pc += 4;
        put_u32(0, pc, enc_i(OP_RECV, 5, 24, 0));                  pc += 4; // r5 = tag_fixnum(350)
        // Out-of-range tile 4 (>= TOTAL_TILES) -> TRAP_NO_ROUTE
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(4, 0)));          pc += 4;
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                 pc += 4; // traps -> r20=1, r22=0x32

        // --- 4a. Cross-cluster EP1 (Cluster 1 SRAM): narrow BE stores + CAS + FAA ---
        put_u32(0, pc, enc_i(OP_STR, 26, 29, 0));                  pc += 4; // Cl1[0] = 0x1122334455667788
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h00AA));             pc += 4;
        put_u32(0, pc, enc_i(OP_STB, 26, 23, 1));                  pc += 4; // byte 1 = AA
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'hBEEF));             pc += 4;
        put_u32(0, pc, enc_i(OP_STH, 26, 23, 2));                  pc += 4; // half 1 = BEEF
        put_u32(0, pc, enc_i(OP_LDR, 23, 30, 16'h40));             pc += 4; // 0xCAFE_BABE
        put_u32(0, pc, enc_i(OP_STW, 26, 23, 4));                  pc += 4; // word 1 = CAFE_BABE
        put_u32(0, pc, enc_i(OP_LDR, 6, 26, 0));                   pc += 4; // r6 = CAFEBABE_BEEFAA88

        // Cross-cluster CAS.TAGGED on Cl1 + 0x28: 0 -> tag_fixnum(77)
        put_u32(0, pc, enc_i(OP_LI, 24, 0, 16'h28));               pc += 4;
        put_u32(0, pc, enc_r(OP_ARITH_RAW, 24, 26, 24, FUNC_ADD)); pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 0));                    pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 21, 0, 77 << 1));              pc += 4;
        put_u32(0, pc, enc_r(OP_CAS_TAGGED, 7, 24, 23, 21));       pc += 4; // r7 = VAL_T

        // 8 cross-cluster FAAs (+tag_fixnum(1)) on Cl1 + 0x20 (racing with Tile 2!)
        put_u32(0, pc, enc_i(OP_LI, 24, 0, 16'h20));               pc += 4;
        put_u32(0, pc, enc_r(OP_ARITH_RAW, 24, 26, 24, FUNC_ADD)); pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 1 << 1));               pc += 4; // delta = fixnum(1)
        for (int k = 0; k < 8; k++) begin
            put_u32(0, pc, enc_r(OP_FAA_FENCE, 21, 24, 23, 0));    pc += 4;
        end

        // --- 4b. EP2 Private LPDDR4X/5: narrow BE stores + FAA + CAS ---
        put_u32(0, pc, enc_i(OP_STR, 27, 29, 0));                  pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h0099));             pc += 4;
        put_u32(0, pc, enc_i(OP_STB, 27, 23, 0));                  pc += 4; // byte 0 = 99
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h4321));             pc += 4;
        put_u32(0, pc, enc_i(OP_STH, 27, 23, 6));                  pc += 4; // half 3 = 4321
        put_u32(0, pc, enc_i(OP_LDR, 8, 27, 0));                   pc += 4; // r8 = 43213344_55667799

        put_u32(0, pc, enc_i(OP_LI, 24, 0, 16'h10));               pc += 4;
        put_u32(0, pc, enc_r(OP_ARITH_RAW, 24, 27, 24, FUNC_ADD)); pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 5 << 1));               pc += 4;
        put_u32(0, pc, enc_r(OP_FAA_FENCE, 21, 24, 23, 0));        pc += 4; // 0 -> fixnum(5)
        put_u32(0, pc, enc_i(OP_LI, 21, 0, 50 << 1));              pc += 4;
        put_u32(0, pc, enc_r(OP_CAS_TAGGED, 19, 24, 23, 21));      pc += 4; // fixnum(5) -> fixnum(50)
        put_u32(0, pc, enc_i(OP_LDR, 9, 24, 0));                   pc += 4; // r9 = fixnum(50)

        // --- 4c. EP3 MegaPad Lent Memory (via lm1_link): narrow BE + FAA + CAS ---
        put_u32(0, pc, enc_i(OP_STR, 28, 29, 0));                  pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h00FE));             pc += 4;
        put_u32(0, pc, enc_i(OP_STB, 28, 23, 2));                  pc += 4; // byte 2 = FE
        put_u32(0, pc, enc_i(OP_LDR, 23, 30, 16'h48));             pc += 4; // 0xDEAD_C0DE
        put_u32(0, pc, enc_i(OP_STW, 28, 23, 4));                  pc += 4; // word 1 = DEAD_C0DE
        put_u32(0, pc, enc_i(OP_LDR, 10, 28, 0));                  pc += 4; // r10 = DEADC0DE_55FE7788

        put_u32(0, pc, enc_i(OP_LI, 24, 0, 16'h10));               pc += 4;
        put_u32(0, pc, enc_r(OP_ARITH_RAW, 24, 28, 24, FUNC_ADD)); pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 12 << 1));              pc += 4;
        put_u32(0, pc, enc_r(OP_FAA_FENCE, 21, 24, 23, 0));        pc += 4; // 0 -> fixnum(12)
        put_u32(0, pc, enc_i(OP_LI, 21, 0, 99 << 1));              pc += 4;
        put_u32(0, pc, enc_r(OP_CAS_TAGGED, 19, 24, 23, 21));      pc += 4; // 12 -> 99
        put_u32(0, pc, enc_i(OP_LDR, 11, 24, 0));                  pc += 4; // r11 = fixnum(99)

        // --- 5. 64-Byte (8-Beat) GC Burst Copy to EP2 LPDDR + POLL/AWAIT.ENGINE ---
        put_u32(0, pc, enc_i(OP_LDR, 24, 30, 16'h20));             pc += 4; // r24 = src (Cl0+0x400)
        put_u32(0, pc, enc_i(OP_LDR, 23, 30, 16'h28));             pc += 4; // r23 = dst (LPDDR+0x400)
        put_u32(0, pc, enc_i(OP_LDR, 21, 30, 16'h38));             pc += 4; // vector hdr (size=7)
        put_u32(0, pc, enc_i(OP_STR, 24, 21, 0));                  pc += 4;
        for (int k = 1; k <= 7; k++) begin
            put_u32(0, pc, enc_i(OP_LI, 21, 0, (1000 + k) << 1));  pc += 4;
            put_u32(0, pc, enc_i(OP_STR, 24, 21, k * 8));          pc += 4;
        end
        // POLL.ENGINE before copy (idle -> T)
        put_u32(0, pc, enc_i(OP_ENQ_COMPACT, 12, 0, FUNC_POLL_ENGINE));  pc += 4; // r12 = T
        // ENQ.COPY rd(size=64), rs1(src=r24), rs2(dst=r23)
        put_u32(0, pc, enc_i(OP_LI, 18, 0, 64));                         pc += 4;
        put_u32(0, pc, enc_r(OP_ENQ_COPY, 18, 24, 23, 0));               pc += 4;
        // POLL.ENGINE immediately while copying (busy -> NIL)
        put_u32(0, pc, enc_i(OP_ENQ_COMPACT, 13, 0, FUNC_POLL_ENGINE));  pc += 4; // r13 = NIL
        // AWAIT.ENGINE (waits for EP2 home-acknowledged burst completion!)
        put_u32(0, pc, enc_i(OP_ENQ_COMPACT, 0, 0, FUNC_AWAIT_ENGINE));  pc += 4;
        // POLL.ENGINE after await (done -> T)
        put_u32(0, pc, enc_i(OP_ENQ_COMPACT, 14, 0, FUNC_POLL_ENGINE));  pc += 4; // r14 = T
        // Read copied payload word 0 from EP2 LPDDR and forwarding ptr from Cl0 SRAM
        put_u32(0, pc, enc_i(OP_LDR, 15, 23, 8));                        pc += 4; // r15 = fixnum(1001)
        put_u32(0, pc, enc_i(OP_LDR, 16, 24, 0));                        pc += 4; // r16 = 0xFF fwd -> dst

        // --- 6. Sync with Cluster 1 Tile 2 and read combined FAA counter ---
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(2, 1)));                pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 1 << 1));                     pc += 4;
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                       pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 2)));                pc += 4;
        put_u32(0, pc, enc_i(OP_RECV, 17, 24, 0));                       pc += 4; // r17 = fixnum(16)
        put_u32(0, pc, enc_x(OP_HALT_NOP, 0));                           pc += 4;

        // ===========================================================
        // CLUSTER 0, TILE 1 (Global Tile ID 1)
        // Verifies LPDDR write AND per-thread double-trap isolation (P2-4):
        // Thread 0 starts Thread 1 which double-traps and halts fail-closed
        // while Thread 0 observes Thread 1 halt via CTL_THREAD_CTRL and finishes.
        // ===========================================================
        put_u64(1, 16'h1000, ADDR_LPDDR_BASE + 64'h0200);
        // Pre-populate Thread 1's trap table at Tile 1 SRAM 0x0800:
        //   0x01 (TRAP_NOT_FIXNUM)    -> 0x0120 (t1_handler_1)
        //   0x03 (TRAP_DIVIDE_BY_ZERO)-> 0x0140 (t1_div_handler — must never run)
        put_u64(1, 16'h0800 + 64'h01 * 8, 64'h0120);
        put_u64(1, 16'h0800 + 64'h03 * 8, 64'h0140);
        pc = 0;
        // Start Thread 1 at PC = 0x0100
        put_u32(1, pc, enc_i(OP_LI, 2, 0, 1));                              pc += 4; // tid = 1
        put_u32(1, pc, enc_i(OP_LI, 3, 0, 16'h0100));                       pc += 4; // entry = 0x100
        put_u32(1, pc, enc_i(OP_CTL_WR, 3, 2, CTL_THREAD_START));           pc += 4;
        // Do Thread 0's LPDDR write
        put_u32(1, pc, enc_i(OP_LI, 10, 0, 16'h1000));                      pc += 4;
        put_u32(1, pc, enc_i(OP_LDR, 11, 10, 0));                           pc += 4;
        put_u32(1, pc, enc_i(OP_SYS_INFO, 1, SYS_TILE_ID, 0));              pc += 4; // r1 = 1
        put_u32(1, pc, enc_i(OP_STR, 11, 1, 0));                            pc += 4; // LPDDR[0x200] = 1
        // Wait for Thread 1 to halt fail-closed (CTL_THREAD_CTRL == 1 -> only T0 active)
        put_u32(1, pc, enc_i(OP_LI, 5, 0, 1));                              pc += 4;
        begin
            int poll_pc = pc;
            put_u32(1, pc, enc_i(OP_CTL_RD, 4, 0, CTL_THREAD_CTRL));        pc += 4;
            put_u32(1, pc, enc_r(OP_ARITH_RAW, 6, 4, 5, FUNC_SUB));         pc += 4;
            // If r6 == 0 (only T0 active), exit loop (+2 instructions); else loop back
            put_u32(1, pc, enc_i(OP_BR_COND, 6, BR_EQ_Z, 16'd2));           pc += 4;
            put_u32(1, pc, enc_x(OP_BR, 26'((poll_pc - pc) >>> 2)));        pc += 4;
        end
        put_u32(1, pc, enc_i(OP_LI, 2, 0, 16'h5A5A));                       pc += 4; // T0 survived
        put_u32(1, pc, enc_x(OP_HALT_NOP, 0));                              pc += 4;

        // Tile 1 Thread 1 entry at 0x0100: install trap table 0x0800, fault at 0x0110
        pc = 16'h0100;
        put_u32(1, pc, enc_i(OP_LI, 1, 0, 16'h0800));                       pc += 4;
        put_u32(1, pc, enc_i(OP_CTL_WR, 1, 0, CTL_TRAP_TABLE));             pc += 4;
        put_u32(1, pc, enc_i(OP_LI, 1, 0, 16'h1111));                       pc += 4; // non-fixnum
        put_u32(1, pc, enc_i(OP_LI, 2, 0, 5 << 1));                         pc += 4; // fixnum(5)
        // PC = 0x0110: first fault -> TRAP_NOT_FIXNUM (0x01)
        put_u32(1, pc, enc_r(OP_ARITH_FIX, 3, 1, 2, FUNC_ADD_FIX));         pc += 4;
        put_u32(1, pc, enc_x(OP_HALT_NOP, 0));                              pc += 4;

        // Tile 1 Thread 1 handler_1 at 0x0120: trigger nested DIV by zero -> double-trap halt
        pc = 16'h0120;
        put_u32(1, pc, enc_i(OP_LI, 7, 0, 16'h2222));                       pc += 4;
        put_u32(1, pc, enc_r(OP_ARITH_RAW, 8, 7, 0, FUNC_DIV));             pc += 4; // double trap!
        put_u32(1, pc, enc_i(OP_LI, 7, 0, 16'h7777));                       pc += 4;
        put_u32(1, pc, enc_x(OP_HALT_NOP, 0));                              pc += 4;

        // Tile 1 Thread 1 div_handler at 0x0140: MUST NEVER EXECUTE
        pc = 16'h0140;
        put_u32(1, pc, enc_i(OP_LI, 9, 0, 16'h4444));                       pc += 4;
        put_u32(1, pc, enc_x(OP_HALT_NOP, 0));                              pc += 4;

        // ===========================================================
        // CLUSTER 1, TILE 2 (Global Tile ID 2)
        // Also tests P3-3 (FENCE.GC stall while gc_engine_busy == 1),
        // P3-4 (SYS_SCAN_COUNT / HEAD_OBJ / HEAD_FIELD / POP_REF),
        // and P3-5 (SEND to halted, clock-gated Tile 3 Q0).
        // ===========================================================
        put_u64(2, 16'h1000, ADDR_CL0_SRAM_BASE);
        put_u64(2, 16'h1008, ADDR_CL1_SRAM_BASE);
        put_u64(2, 16'h1010, ADDR_CL1_SRAM_BASE + 64'h0600);                // scan obj addr
        put_u64(2, 16'h1018, make_header(HDR_VECTOR, 16'd3, 32'h22));       // 3-field vector hdr
        put_u64(2, 16'h1020, (ADDR_CL1_SRAM_BASE + 64'h0700) | 64'd1);      // field 0: general ref
        put_u64(2, 16'h1028, (ADDR_CL1_SRAM_BASE + 64'h0720) | 64'd3);      // field 2: cons ref
        pc = 0;
        put_u32(2, pc, enc_i(OP_LI, 30, 0, 16'h1000));             pc += 4;
        put_u32(2, pc, enc_i(OP_LDR, 25, 30, 0));                  pc += 4; // r25 = Cl0 SRAM (EP0)
        put_u32(2, pc, enc_i(OP_LDR, 26, 30, 8));                  pc += 4; // r26 = Cl1 SRAM (local)
        // Receive VC0 msg on Q0 and VC1 msg on Q2 from Cluster 0 Tile 0
        put_u32(2, pc, enc_i(OP_LI, 24, 0, qdesc(2, 0)));          pc += 4;
        put_u32(2, pc, enc_i(OP_RECV, 1, 24, 0));                  pc += 4; // r1 = fixnum(100)
        put_u32(2, pc, enc_i(OP_LI, 24, 0, qdesc(2, 2)));          pc += 4;
        put_u32(2, pc, enc_i(OP_RECV, 2, 24, 0));                  pc += 4; // r2 = fixnum(250)
        put_u32(2, pc, enc_r(OP_ARITH_FIX, 3, 1, 2, FUNC_ADD_FIX)); pc += 4; // r3 = fixnum(350)
        put_u32(2, pc, enc_i(OP_LI, 24, 0, qdesc(0, 3)));          pc += 4;
        put_u32(2, pc, enc_s(OP_SEND, 24, 3, 0));                  pc += 4;
        // 8 local FAAs on Cl1 + 0x20 (racing with Cluster 0 Tile 0's 8 remote FAAs!)
        put_u32(2, pc, enc_i(OP_LI, 24, 0, 16'h20));               pc += 4;
        put_u32(2, pc, enc_r(OP_ARITH_RAW, 24, 26, 24, FUNC_ADD)); pc += 4;
        put_u32(2, pc, enc_i(OP_LI, 23, 0, 1 << 1));               pc += 4;
        for (int k = 0; k < 8; k++) begin
            put_u32(2, pc, enc_r(OP_FAA_FENCE, 21, 24, 23, 0));    pc += 4;
        end
        // Read Cluster 0's booted image word 0 across NoC (EP1 -> EP0)
        put_u32(2, pc, enc_i(OP_LDR, 4, 25, 0));                   pc += 4;
        // --- P3-3 & P3-4: ENQ.SCAN + FENCE.GC stall + SYS_SCAN_* FIFO drain ---
        put_u32(2, pc, enc_i(OP_LDR, 27, 30, 16'h10));             pc += 4; // r27 = Cl1 + 0x600
        put_u32(2, pc, enc_i(OP_LDR, 28, 30, 16'h18));             pc += 4; // vector hdr
        put_u32(2, pc, enc_i(OP_STR, 27, 28, 0));                  pc += 4;
        put_u32(2, pc, enc_i(OP_LDR, 28, 30, 16'h20));             pc += 4; // field 0: general ref
        put_u32(2, pc, enc_i(OP_STR, 27, 28, 8));                  pc += 4;
        put_u32(2, pc, enc_i(OP_LI, 28, 0, 42 << 1));              pc += 4; // field 1: fixnum (skip)
        put_u32(2, pc, enc_i(OP_STR, 27, 28, 16));                 pc += 4;
        put_u32(2, pc, enc_i(OP_LDR, 28, 30, 16'h28));             pc += 4; // field 2: cons ref
        put_u32(2, pc, enc_i(OP_STR, 27, 28, 24));                 pc += 4;
        put_u32(2, pc, enc_i(OP_LI, 29, 0, 32));                   pc += 4; // region size = 32B
        put_u32(2, pc, enc_r(OP_ENQ_SCAN, 0, 27, 29, 0));          pc += 4; // start Cluster 1 scanner
        put_u32(2, pc, enc_i(OP_SYS_INFO, 6, SYS_GC_STATUS, 0));   pc += 4; // r6 = 1 (busy)
        put_u32(2, pc, enc_r(OP_FAA_FENCE, 0, 0, 0, FUNC_FENCE_GC)); pc += 4; // stall in S_FENCE_GC!
        put_u32(2, pc, enc_i(OP_SYS_INFO, 7, SYS_GC_STATUS, 0));   pc += 4; // r7 = 0 (idle)
        put_u32(2, pc, enc_i(OP_SYS_INFO, 8, SYS_SCAN_COUNT, 0));      pc += 4; // r8 = 2
        put_u32(2, pc, enc_i(OP_SYS_INFO, 9, SYS_SCAN_HEAD_OBJ, 0));   pc += 4; // r9 = Cl1+0x600
        put_u32(2, pc, enc_i(OP_SYS_INFO, 10, SYS_SCAN_HEAD_FIELD, 0)); pc += 4; // r10 = 0
        put_u32(2, pc, enc_i(OP_SYS_INFO, 11, SYS_SCAN_POP_REF, 0));   pc += 4; // r11 = ref0
        put_u32(2, pc, enc_i(OP_SYS_INFO, 12, SYS_SCAN_COUNT, 0));     pc += 4; // r12 = 1
        put_u32(2, pc, enc_i(OP_SYS_INFO, 13, SYS_SCAN_HEAD_OBJ, 0));  pc += 4; // r13 = Cl1+0x600
        put_u32(2, pc, enc_i(OP_SYS_INFO, 14, SYS_SCAN_HEAD_FIELD, 0)); pc += 4; // r14 = 2
        put_u32(2, pc, enc_i(OP_SYS_INFO, 15, SYS_SCAN_POP_REF, 0));   pc += 4; // r15 = ref2
        put_u32(2, pc, enc_i(OP_SYS_INFO, 16, SYS_SCAN_COUNT, 0));     pc += 4; // r16 = 0
        // Wait for Tile 0's FAA-done signal on Q1, read final FAA count, reply on Tile 0 Q2
        put_u32(2, pc, enc_i(OP_LI, 22, 0, qdesc(2, 1)));          pc += 4;
        put_u32(2, pc, enc_i(OP_RECV, 21, 22, 0));                 pc += 4;
        // --- P3-5: Send message to already-halted, clock-gated Tile 3 Q0 ---
        put_u32(2, pc, enc_i(OP_LI, 22, 0, qdesc(3, 0)));          pc += 4;
        put_u32(2, pc, enc_i(OP_LI, 19, 0, 777 << 1));             pc += 4;
        put_u32(2, pc, enc_s(OP_SEND, 22, 19, 0));                 pc += 4;
        put_u32(2, pc, enc_i(OP_LDR, 5, 24, 0));                   pc += 4; // r5 = fixnum(16)
        put_u32(2, pc, enc_i(OP_LI, 22, 0, qdesc(0, 2)));          pc += 4;
        put_u32(2, pc, enc_s(OP_SEND, 22, 5, 0));                  pc += 4;
        put_u32(2, pc, enc_x(OP_HALT_NOP, 0));                     pc += 4;

        // ===========================================================
        // CLUSTER 1, TILE 3 (Global Tile ID 3)
        // ===========================================================
        put_u64(3, 16'h1000, ADDR_CL0_SRAM_BASE + 64'h0200);
        pc = 0;
        put_u32(3, pc, enc_i(OP_LI, 10, 0, 16'h1000));             pc += 4;
        put_u32(3, pc, enc_i(OP_LDR, 11, 10, 0));                  pc += 4;
        put_u32(3, pc, enc_i(OP_SYS_INFO, 1, SYS_TILE_ID, 0));     pc += 4; // r1 = 3
        put_u32(3, pc, enc_i(OP_STR, 11, 1, 0));                   pc += 4; // Cl0[0x200] = 3
        put_u32(3, pc, enc_x(OP_HALT_NOP, 0));                     pc += 4;
    endtask

    // ---------------------------------------------------------------
    // Helper: read sideband identity word in reset
    // ---------------------------------------------------------------
    logic [63:0] sb_id_got;
    task automatic read_sb_id(input logic [7:0] idx);
        int g = 0;
        @(negedge clk);
        sb_id_index = idx;
        sb_id_req   = 1'b1;
        @(negedge clk);
        while (!sb_id_ack && g < 20) begin
            @(negedge clk);
            g++;
        end
        sb_id_got = sb_id_data;
        sb_id_req = 1'b0;
        @(negedge clk);
    endtask

    // ---------------------------------------------------------------
    // Test 4B: Direct 3-VC Hard-QoS, Anti-Starvation & Burst-Lock Suite
    // ---------------------------------------------------------------
    task automatic run_noc_qos_tests();
        $display("=== Test 4B: 3-VC Hard QoS, Anti-Starvation & Burst Lock on lm1_noc ===");
        q_rst_n            = 1'b0;
        q_m_req_valid      = 4'b0000;
        q_m_req_burst_last = 4'b1111;
        q_s_req_ready      = 4'b1111;
        q_vc0              = NOC_VC_MUTATOR;
        q_vc1              = NOC_VC_GC;
        q_vc3              = NOC_VC_CTRL;
        q_addr0            = ADDR_LPDDR_BASE + 64'h00;
        q_addr1            = ADDR_LPDDR_BASE + 64'h08;
        q_addr3            = ADDR_LPDDR_BASE + 64'h10;
        q_wdata0           = 64'd0;
        q_blen0            = 4'd1;
        q_blen3            = 4'd1;
        repeat (3) @(negedge clk);
        q_rst_n = 1'b1;
        @(negedge clk);

        // --- Subtest A: Simultaneous 1-shot VC2 + VC1 + VC0 -> strict VC2, VC1, VC0 order ---
        begin
            logic [1:0] order [0:2];
            int cnt = 0;
            // EP0=VC0, EP1=VC1, EP3=VC2 all targeting EP2 (LPDDR) at once
            q_vc0         = NOC_VC_MUTATOR;
            q_vc1         = NOC_VC_GC;
            q_vc3         = NOC_VC_CTRL;
            q_addr0       = ADDR_LPDDR_BASE + 64'h00;
            q_addr1       = ADDR_LPDDR_BASE + 64'h08;
            q_addr3       = ADDR_LPDDR_BASE + 64'h10;
            q_m_req_valid = 4'b1011; // EP3 (VC2), EP1 (VC1), EP0 (VC0)

            for (int c = 0; c < 3; c++) begin
                #1;
                if (q_s_req_valid[NOC_EP_LPDDR]) begin
                    order[cnt] = q_s_req_vc[NOC_EP_LPDDR];
                    cnt++;
                end
                @(posedge clk);
                // Drop valid for whichever EP just won
                #1;
                if (q_m_req_ready[3]) q_m_req_valid[3] = 1'b0;
                if (q_m_req_ready[1]) q_m_req_valid[1] = 1'b0;
                if (q_m_req_ready[0]) q_m_req_valid[0] = 1'b0;
                @(negedge clk);
            end
            q_m_req_valid = 4'b0000;
            check("3-VC simultaneous injection: strict VC2 -> VC1 -> VC0 order",
                  cnt == 3 && order[0] == NOC_VC_CTRL &&
                  order[1] == NOC_VC_GC && order[2] == NOC_VC_MUTATOR);
        end

        // --- Subtest B: Continuous 60-cycle flood of VC2 + VC1 + VC0 -> bounded anti-starvation ---
        begin
            int g_vc0 = 0, g_vc1 = 0, g_vc2 = 0;
            int vc0_gap = 0, vc0_max_gap = 0;
            int vc1_gap = 0, vc1_max_gap = 0;

            q_vc0              = NOC_VC_MUTATOR;
            q_vc1              = NOC_VC_GC;
            q_vc3              = NOC_VC_CTRL;
            q_m_req_valid      = 4'b1011;
            q_m_req_burst_last = 4'b1111;

            for (int c = 0; c < 60; c++) begin
                #1;
                if (q_s_req_valid[NOC_EP_LPDDR]) begin
                    case (q_s_req_vc[NOC_EP_LPDDR])
                        NOC_VC_MUTATOR: begin
                            g_vc0++;
                            if (vc0_gap > vc0_max_gap) vc0_max_gap = vc0_gap;
                            vc0_gap = 0;
                            vc1_gap++;
                        end
                        NOC_VC_GC: begin
                            g_vc1++;
                            if (vc1_gap > vc1_max_gap) vc1_max_gap = vc1_gap;
                            vc1_gap = 0;
                            vc0_gap++;
                        end
                        NOC_VC_CTRL: begin
                            g_vc2++;
                            vc0_gap++;
                            vc1_gap++;
                        end
                        default: ;
                    endcase
                end
                @(posedge clk);
                @(negedge clk);
            end
            q_m_req_valid = 4'b0000;
            $display("      [QoS flood 60 cyc] grants: VC2=%0d VC1=%0d VC0=%0d (max_defer VC1=%0d VC0=%0d)",
                     g_vc2, g_vc1, g_vc0, vc1_max_gap, vc0_max_gap);
            check("QoS flood: VC2 receives majority priority bandwidth", g_vc2 > g_vc1 && g_vc2 > g_vc0);
            check("QoS flood: VC0 never starves (bounded <= MAX_DEFER+2)",
                  g_vc0 >= 4 && vc0_max_gap <= (NOC_MAX_DEFER + 2));
            check("QoS flood: VC1 never starves (bounded <= MAX_DEFER+2)",
                  g_vc1 >= 4 && vc1_max_gap <= (NOC_MAX_DEFER + 2));
        end

        // --- Subtest C: 8-beat 64B burst lock (VC2 cannot interleave mid-burst) ---
        begin
            logic burst_clean = 1'b1;
            logic vc2_won_after = 1'b0;
            q_vc0   = NOC_VC_GC;
            q_addr0 = ADDR_LPDDR_BASE + 64'h80;
            q_blen0 = 4'd8;
            q_vc3   = NOC_VC_CTRL;
            q_addr3 = ADDR_LPDDR_BASE + 64'hC0;
            q_blen3 = 4'd1;

            for (int beat = 0; beat < 8; beat++) begin
                q_m_req_valid[0]      = 1'b1;
                q_wdata0              = 64'hB000 + 64'(beat);
                q_m_req_burst_last[0] = (beat == 7);
                // Inject competing VC2 starting at beat 1!
                q_m_req_valid[3]      = (beat >= 1);
                q_m_req_burst_last[3] = 1'b1;
                #1;
                if (!q_s_req_valid[NOC_EP_LPDDR] ||
                    q_s_req_src_ep[NOC_EP_LPDDR] != NOC_EP_CL0 ||
                    q_s_req_wdata[NOC_EP_LPDDR] != (64'hB000 + 64'(beat)))
                    burst_clean = 1'b0;
                @(posedge clk);
                @(negedge clk);
            end
            // On the very next cycle, EP0 drops and VC2 must win immediately!
            q_m_req_valid[0] = 1'b0;
            q_m_req_valid[3] = 1'b1;
            #1;
            if (q_s_req_valid[NOC_EP_LPDDR] && q_s_req_vc[NOC_EP_LPDDR] == NOC_VC_CTRL)
                vc2_won_after = 1'b1;
            @(posedge clk);
            @(negedge clk);
            q_m_req_valid = 4'b0000;
            check("64B burst lock: all 8 VC1 beats contiguous (no VC2 interleaving)", burst_clean);
            check("64B burst lock: competing VC2 wins immediately after burst_last", vc2_won_after);
        end
    endtask

    // ---------------------------------------------------------------
    // Main simulation sequence
    // ---------------------------------------------------------------
    initial begin
        int ncycles;
        logic [63:0] r0_t0 [0:31];
        logic [63:0] r0_t2 [0:31];

        for (int i = 0; i < LPDDR_WORDS; i++) lpddr_mem[i] = 64'd0;
        for (int i = 0; i < MP_WORDS; i++)    mp_mem[i]    = 64'd0;
        for (int t = 0; t < TILES_PER_CLUSTER; t++) begin
            c0_ext_addr[t]  = '0; c0_ext_wdata[t] = '0; c0_dbg_addr[t] = '0;
            c1_ext_addr[t]  = '0; c1_ext_wdata[t] = '0; c1_dbg_addr[t] = '0;
        end

        // Stage 16-word boot image in MegaPad external memory (0x0010_0000)
        for (int w = 0; w < 16; w++)
            mp_mem[w] = 64'hB007_0000_0000_0000 | 64'(w * 17 + 5);

        build_programs();

        // Release power-on reset while holding sb_rst_n = 0 (chiplet reset)
        por_n    = 1'b0;
        sb_rst_n = 1'b0;
        repeat (4) @(negedge clk);
        por_n = 1'b1;
        repeat (2) @(negedge clk);

        $display("=== Test 1: Sideband Identity & Program Load in Reset ===");
        check("sb_present is high in reset", sb_present == 1'b1);
        read_sb_id(8'd0);
        check("sideband identity word 0 == CHIP v1 (0x43484950_00000001)",
              sb_id_got == 64'h4348_4950_0000_0001);
        read_sb_id(8'd1);
        check("sideband identity word 1 == LM1 (0x00000000_00314D4C)",
              sb_id_got == 64'h0000_0000_0031_4D4C);

        // Load all 4 tile SRAMs while chiplet is held in reset
        c0_ext_en = 2'b11; c0_ext_we = 2'b11;
        c1_ext_en = 2'b11; c1_ext_we = 2'b11;
        for (int i = 0; i < TILE_WORDS; i++) begin
            for (int t = 0; t < TILES_PER_CLUSTER; t++) begin
                c0_ext_addr[t]  = i[TILE_MEM_LOG2-1:0];
                c0_ext_wdata[t] = img[t][i];
                c1_ext_addr[t]  = i[TILE_MEM_LOG2-1:0];
                c1_ext_wdata[t] = img[TILES_PER_CLUSTER + t][i];
            end
            @(negedge clk);
        end
        c0_ext_en = 2'b00; c0_ext_we = 2'b00;
        c1_ext_en = 2'b00; c1_ext_we = 2'b00;
        repeat (2) @(negedge clk);

        // Release chiplet reset -> lm1_link_boot fetches 16-word boot image!
        $display("=== Test 1B/2/3/4A: Full 2-Cluster Boot, Doorbells, Messaging, Multi-Home & 64B GC Burst ===");
        sb_rst_n = 1'b1;

        // Wait for boot_done
        ncycles = 0;
        while (!boot_done && !boot_failed && ncycles < 5000) begin
            @(posedge clk);
            ncycles++;
        end
        check("lm1_link_boot completed cleanly (boot_done=1, boot_failed=0)",
              boot_done && !boot_failed);
        check("lm1_link_boot fetched 16 words in two 64-byte (8-word) bursts",
              mp_boot_bursts == 2);
        check("boot_arg propagated to runtime (0x0010_F000)", boot_arg == 64'h0010_F000);

        // Send inbound MegaPad doorbell (src = 42 = 0x2A) -> Cluster 0 Tile 0 Q0
        @(negedge clk);
        lk_dbt_valid = 1'b1;
        lk_dbt_src   = 8'd42;
        while (!lk_dbt_ready) @(negedge clk);
        @(negedge clk);
        lk_dbt_valid = 1'b0;

        // Also verify TACC.STORE into Cluster 1 lent SRAM (0x0002_1080_0400)
        // Install lend slot 0 covering Cluster 1 [0x0002_1080_0400, 0x0002_1080_0800)
        @(negedge clk);
        lend_valid = 1'b1;
        lend_index = 8'd0;
        lend_base  = ADDR_CL1_SRAM_BASE + 64'h0400;
        lend_limit = ADDR_CL1_SRAM_BASE + 64'h0800;
        lend_write = 1'b1;
        while (!lend_ready) @(negedge clk);
        @(negedge clk);
        lend_valid = 1'b0;

        // Send 1 × 64-byte TACC.STORE unit into Cluster 1 lent SRAM
        @(negedge clk);
        lk_wq_valid = 1'b1;
        lk_wq_addr  = ADDR_CL1_SRAM_BASE + 64'h0400;
        lk_wq_len   = 8'd0;
        lk_wq_zeros = 8'd0;
        for (int w = 0; w < 8; w++)
            lk_wq_data[w*64 +: 64] = 64'h7ACC_1100_0000_0000 | 64'(w);
        while (!lk_wq_ready) @(negedge clk);
        @(negedge clk);
        lk_wq_valid = 1'b0;

        // Wait for write answer
        begin
            int wg = 0;
            while (!lk_wa_valid && wg < 200) begin
                @(negedge clk);
                wg++;
            end
            check("TACC.STORE into Cluster 1 lent SRAM answered LK_OK",
                  lk_wa_valid && lk_wa_code == 2'd0);
        end

        // Run all 4 tiles until halted, monitoring FENCE.GC stalls (P3-3)
        // and Tile 3 clock gating while halted (P3-5).
        begin
            int  t2_fence_gc_stalls = 0;
            int  t3_halted_sys_cycs = 0;
            int  t3_gated_cycs      = 0;
            bit  t3_seen_halt       = 1'b0;
            logic [63:0] t3_halt_core_cyc  = 64'd0;
            logic [63:0] t3_final_core_cyc = 64'd0;

            ncycles = 0;
            while ((c0_tile_halted != 2'b11 || c1_tile_halted != 2'b11) && ncycles < MAX_CYCLES) begin
                @(posedge clk);
                ncycles++;
                if (u_dut.u_cluster1.gen_tiles[0].u_tile.u_core.u_ctrl.state.name() == "S_FENCE_GC" &&
                    u_dut.u_cluster1.gc_busy)
                    t2_fence_gc_stalls++;
                if (c1_tile_halted[1]) begin
                    if (!t3_seen_halt) begin
                        t3_seen_halt     = 1'b1;
                        t3_halt_core_cyc = u_dut.u_cluster1.gen_tiles[1].u_tile.u_core.u_ctrl.cyc;
                    end
                    t3_halted_sys_cycs++;
                    if (!u_dut.u_cluster1.gen_tiles[1].u_tile.core_clk_en)
                        t3_gated_cycs++;
                end
            end
            repeat (4) @(negedge clk);
            t3_final_core_cyc = u_dut.u_cluster1.gen_tiles[1].u_tile.u_core.u_ctrl.cyc;

            check("all 4 tiles across Cluster 0 & Cluster 1 halted cleanly",
                  c0_tile_halted == 2'b11 && c1_tile_halted == 2'b11);
            $display("      [2-cluster run completed in %0d cycles; T2 FENCE.GC stalls=%0d; T3 gated=%0d/%0d cyc, core_cyc +%0d]",
                     ncycles, t2_fence_gc_stalls, t3_gated_cycs, t3_halted_sys_cycs,
                     t3_final_core_cyc - t3_halt_core_cyc);

            // Snapshot Tile 0 & Tile 2 registers directly
            for (int r = 0; r < 32; r++) begin
                r0_t0[r] = u_dut.u_cluster0.gen_tiles[0].u_tile.u_core.u_regfile.regs[r];
                r0_t2[r] = u_dut.u_cluster1.gen_tiles[0].u_tile.u_core.u_regfile.regs[r];
            end

            // --- Verify P3-3 & P3-4: FENCE.GC stall + SYS_SCAN_* FIFO drain ---
            check("P3-3: Tile 2 FENCE.GC stalled while Cluster 1 gc_busy==1",
                  t2_fence_gc_stalls >= 1 && r0_t2[6] == 64'd1 && r0_t2[7] == 64'd0);
            check("P3-4: SYS_SCAN_COUNT/HEAD_OBJ/HEAD_FIELD/POP_REF drained 2 refs accurately",
                  r0_t2[8]  == 64'd2 &&
                  r0_t2[9]  == (ADDR_CL1_SRAM_BASE + 64'h0600) &&
                  r0_t2[10] == 64'd0 &&
                  r0_t2[11] == ((ADDR_CL1_SRAM_BASE + 64'h0700) | 64'd1) &&
                  r0_t2[12] == 64'd1 &&
                  r0_t2[13] == (ADDR_CL1_SRAM_BASE + 64'h0600) &&
                  r0_t2[14] == 64'd2 &&
                  r0_t2[15] == ((ADDR_CL1_SRAM_BASE + 64'h0720) | 64'd3) &&
                  r0_t2[16] == 64'd0);

            // --- Verify P3-5: Halted tile clock gating + external queue wake ---
            check("P3-5: Halted Tile 3 clock-gated (>100 gated cyc, core cyc delta <= 4)",
                  t3_halted_sys_cycs >= 100 && t3_gated_cycs >= 100 &&
                  (t3_final_core_cyc - t3_halt_core_cyc) <= 64'd4);
            check("P3-5: Halted Tile 3 received external SEND(777) into Q0 while clock-gated",
                  !u_dut.u_cluster1.gen_tiles[1].u_tile.mq_empty[0] &&
                  u_dut.u_cluster1.gen_tiles[1].u_tile.u_core.u_msg_queue.mem[0][0] == tag_fixnum(64'd777));

            // --- Verify P2-4: Multi-thread double-trap isolation on Cluster 0 Tile 1 ---
            check("P2-4: Tile 1 Thread 1 double-trapped fail-closed while Thread 0 survived",
                  u_dut.u_cluster0.gen_tiles[1].u_tile.u_core.u_regfile.regs[2] == 64'h5A5A &&
                  u_dut.u_cluster0.gen_tiles[1].u_tile.u_core.u_regfile.regs[32 + 7] == 64'h2222 &&
                  u_dut.u_cluster0.gen_tiles[1].u_tile.u_core.u_regfile.regs[32 + 9] == 64'd0 &&
                  u_dut.u_cluster0.gen_tiles[1].u_tile.u_core.u_ctrl.thr_trap_cause[1] == 8'h01 &&
                  u_dut.u_cluster0.gen_tiles[1].u_tile.u_core.u_ctrl.thr_trap_pc[1] == 64'h0110 &&
                  u_dut.u_cluster0.gen_tiles[1].u_tile.u_core.u_ctrl.thr_in_trap[1] == 1'b1);
        end

        // --- Verify Scenario 1: Boot & Doorbells & TACC.STORE ---
        check("Tile 0 read boot image word 0 from Cl0 SRAM", r0_t0[1] == 64'hB007_0000_0000_0005);
        check("Tile 0 read boot image word 15 from Cl0 SRAM", r0_t0[2] == 64'hB007_0000_0000_0104);
        check("Tile 0 received MegaPad doorbell src=42 on Q0 as fixnum(42)",
              r0_t0[3] == tag_fixnum(64'd42));
        check("MegaPad received exact 1 valid outbound doorbell dst=43 (invalid words dropped)",
              dbr_count == 1 && dbr_log[0] == 8'd43);
        check("Cluster 1 SRAM holds TACC.STORE 64-byte image at 0x0002_1080_0400",
              u_dut.u_cluster1.u_cluster_sram.mem[12'h080] == 64'h7ACC_1100_0000_0000 &&
              u_dut.u_cluster1.u_cluster_sram.mem[12'h087] == 64'h7ACC_1100_0000_0007);

        // --- Verify Scenario 2: Cross-Cluster Messaging ---
        check("Cluster 1 Tile 2 received VC0 msg (100) & VC1 Q2 msg (250) from Cl0 Tile 0",
              r0_t2[1] == tag_fixnum(64'd100) && r0_t2[2] == tag_fixnum(64'd250));
        check("Cluster 0 Tile 0 received cross-cluster reply (350) from Cl1 Tile 2",
              r0_t0[5] == tag_fixnum(64'd350));
        check("SEND to tile 4 (>= TOTAL_TILES) trapped TRAP_NO_ROUTE (0x32)",
              r0_t0[20] == 64'd1 && r0_t0[22] == {56'd0, TRAP_NO_ROUTE});

        // --- Verify Scenario 3: Multi-Home Memory, Narrow BE Stores & Cross-Cluster Atomics ---
        check("EP1 (Cl1 SRAM): STB/STH/STW preserved sibling bytes -> 0xCAFEBABE_BEEFAA88",
              r0_t0[6] == 64'hCAFE_BABE_BEEF_AA88);
        check("EP1 (Cl1 SRAM): cross-cluster CAS.TAGGED succeeded (VAL_T)",
              r0_t0[7] == VAL_T);
        check("EP1 (Cl1 SRAM): 16 racing cross-cluster FAAs (Cl0 T0 + Cl1 T2) == fixnum(16)",
              r0_t0[17] == tag_fixnum(64'd16) && r0_t2[5] == tag_fixnum(64'd16));
        check("EP0 (Cl0 SRAM): Cl1 Tile 2 read Cl0 boot word 0 across NoC",
              r0_t2[4] == 64'hB007_0000_0000_0005);
        check("EP0 (Cl0 SRAM): Cl1 Tile 3 wrote TILE.ID=3 into Cl0 SRAM[0x200]",
              u_dut.u_cluster0.u_cluster_sram.mem[12'h040] == 64'd3);
        check("EP2 (LPDDR): STB/STH preserved sibling bytes -> 0x43213344_55667799",
              r0_t0[8] == 64'h4321_3344_5566_7799);
        check("EP2 (LPDDR): FAA + CAS.TAGGED -> fixnum(50)",
              r0_t0[9] == tag_fixnum(64'd50));
        check("EP2 (LPDDR): Cl0 Tile 1 wrote TILE.ID=1 into LPDDR[0x200]",
              lpddr_mem[14'h040] == 64'd1);
        check("EP3 (MegaPad lent mem via lm1_link): STB/STW -> 0xDEADC0DE_55FE7788",
              r0_t0[10] == 64'hDEAD_C0DE_55FE_7788);
        check("EP3 (MegaPad lent mem via lm1_link): FAA + CAS.TAGGED -> fixnum(99)",
              r0_t0[11] == tag_fixnum(64'd99));

        // --- Verify Scenario 4A: 64-Byte (8-Beat) GC Burst Copy to EP2 LPDDR + POLL/AWAIT ---
        check("POLL.ENGINE returned T before copy, NIL while busy, T after AWAIT.ENGINE",
              r0_t0[12] == VAL_T && r0_t0[13] == VAL_NIL && r0_t0[14] == VAL_T);
        check("GC copy emitted 64-byte (8-beat) VC1 burst received cleanly at EP2 LPDDR",
              lp_burst8_writes >= 1 && lp_vc1_burst8_ok >= 1);
        check("EP2 LPDDR holds copied 8-word object (payload 0 == fixnum(1001))",
              r0_t0[15] == tag_fixnum(64'd1001) &&
              lpddr_mem[14'h080] == make_header(HDR_VECTOR, 16'd7, 32'hAB) &&
              lpddr_mem[14'h087] == tag_fixnum(64'd1007));
        check("Cluster 0 source Word 0 holds 0xFF forwarding pointer -> EP2 LPDDR dst",
              r0_t0[16] == {8'hFF, 53'((ADDR_LPDDR_BASE + 64'h0400) >> 3), TAG_HEADER});

        // --- Run Scenario 4B: 3-VC Hard QoS, Anti-Starvation & Burst Lock ---
        run_noc_qos_tests();

        $display("");
        $display("2-Cluster NoC + Chiplet Top Results: %0d/%0d passed, %0d failed",
                 pass_count, pass_count + fail_count, fail_count);
        if (fail_count == 0)
            $display("ALL TESTS PASSED");
        else
            $display("TESTS FAILED");
        $finish;
    end

endmodule
