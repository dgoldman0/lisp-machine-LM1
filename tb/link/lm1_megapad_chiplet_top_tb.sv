// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// lm1_megapad_chiplet_top_tb.sv — Joint MegaPad-RTL <-> LM-1 Chiplet-Top Bench
//
// Joins MegaPad's real host-link RTL (mp64_chiplet_port, mp64_tacc_transfer,
// mp64_mailbox, mp64_extmem_arb, mp64_extmem + burst-capable PHY) directly
// pin-for-pin to LM-1's full 2-cluster, 3-VC hard-QoS Leviathan chiplet top
// (lm1_chiplet_top: 2 clusters x 2 tiles, lm1_noc, lm1_link, lm1_link_boot,
// and EP2 private LPDDR responder).
//
// End-to-end scenarios verified across BOTH real RTL chips running live:
//   1. Sideband identity discovery in reset via mp64_chiplet_port registers
//   2. Boot image fetch (16 words = 2 x 64-byte bursts) through real
//      mp64_chiplet_port -> mp64_extmem_arb -> mp64_extmem into Cluster 0 SRAM
//   3. Real MegaPad mp64_tacc_transfer TACC.STORE (EW_U8, 256 B) into lent
//      Cluster 0 SRAM and Cluster 1 SRAM, read back by live tiles on both clusters
//   4. Bidirectional doorbells through real mp64_mailbox <-> mp64_chiplet_port
//      <-> Cluster 0 Tile 0 Q0/Q1 (checking IPI/EF raise and MBOX_ACK clear)
//   5. Live tiles on BOTH Cluster 0 (EP0->EP3) and Cluster 1 (EP1->EP3) reading,
//      narrow-writing (STB/STW), and executing FAA/CAS.TAGGED against MegaPad
//      lent external memory, plus a 64-byte (8-word) Cluster 0 GC ENQ.COPY
//      burst landing in MegaPad external memory in one 8-beat PHY write burst
//   6. Refused write from a live LM-1 tile into MegaPad's read-only boot range:
//      mp64_chiplet_port records FAULT_ADDR/FAULT_INFO and protects xmem
//   7. Concurrent EP2 private LPDDR access from Cluster 0 Tile 1
//   8. Clean STOP_REQ -> runtime_stopped -> RESET_HOLD lifecycle
//
// Built and run by tb/link/run_link_tests.sh when MEGAPAD_ROOT is set.
// ============================================================================
module lm1_megapad_chiplet_top_tb;
    import lm1_pkg::*;

    localparam int TILES_PER_CLUSTER = 2;
    localparam int TILE_MEM_LOG2     = 11;  // 2048 words = 16 KiB per tile
    localparam int CLUSTER_MEM_LOG2  = 12;  // 4096 words = 32 KiB per cluster
    localparam int LPDDR_MEM_LOG2    = 13;  // 8192 words = 64 KiB EP2 LPDDR
    localparam int MAX_CYCLES        = 200000;

    localparam logic [7:0]  PORT_ID = 8'd16;
    localparam logic [63:0] WINDOW  = 64'h0100_0000_0000_0000;

    localparam logic [3:0]  EW_U8      = 4'd0;
    localparam logic [2:0]  FAULT_NONE = 3'd0;

    logic clk = 1'b0;
    always #5 clk = ~clk;
    logic rst_n = 1'b0;  // MegaPad reset and LM-1 power-on reset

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

    // ------------------------------------------------------------------
    // Host-link pin-to-pin wires between mp64_chiplet_port and lm1_chiplet_top
    // ------------------------------------------------------------------
    logic        lk_rq_valid, lk_rq_ready, lk_rq_wen, lk_rq_cancel;
    logic [63:0] lk_rq_addr, lk_rq_wdata;
    logic [1:0]  lk_rq_size;
    logic [7:0]  lk_rq_len;
    logic        lk_rs_valid, lk_rs_ready, lk_rs_last;
    logic [63:0] lk_rs_rdata;
    logic [1:0]  lk_rs_code;
    logic         lk_wq_valid, lk_wq_ready, lk_wq_cancel;
    logic [63:0]  lk_wq_addr;
    logic [511:0] lk_wq_data;
    logic [7:0]   lk_wq_len, lk_wq_zeros;
    logic         lk_wa_valid, lk_wa_ready;
    logic [1:0]   lk_wa_code;
    logic        lk_dbt_valid, lk_dbt_ready, lk_dbr_valid, lk_dbr_ready;
    logic [7:0]  lk_dbt_src, lk_dbr_dst;
    logic        sb_present, sb_rst_n, sb_stop_req, sb_stopped, sb_ready;
    logic        sb_id_req, sb_id_ack;
    logic [7:0]  sb_id_index;
    logic [63:0] sb_id_data, sb_boot_addr, sb_boot_len, sb_boot_arg;

    // ------------------------------------------------------------------
    // MegaPad RTL side: port bridge, TACC transfer stage, mailbox, extmem arb + ctrl
    // ------------------------------------------------------------------
    logic        reg_sel = 1'b0, reg_wen = 1'b0;
    logic [3:0]  reg_idx = 4'd0;
    logic [63:0] reg_wdata = 64'd0;
    logic [63:0] reg_rdata;

    logic         m_req, m_wen, m_ack, m_error, m_last;
    logic [63:0]  m_addr, m_wdata, m_rdata;
    logic [1:0]   m_size;
    logic [3:0]   m_burst_len;
    logic [511:0] m_burst_wdata;
    logic [7:0]   m_weight;
    logic [15:0]  m_bwlimit;

    logic        mb_db_valid, mb_take_valid, mb_send_valid;
    logic [7:0]  mb_db_src, mb_take_src, mb_send_dst;

    logic         tl_valid, tl_ready, tl_cancel;
    logic         tl_done, tl_error, tl_cancel_done;
    logic [7:0]   tl_port, tl_len, tl_zeros;
    logic [63:0]  tl_addr;
    logic [511:0] tl_data;

    mp64_chiplet_port #(
        .RANGES     (8),
        .RANGE_BITS (3),
        .PORT_ID    (PORT_ID),
        .EXT_BASE   (64'h0000_0000_0010_0000),
        .EXT_LIMIT  (64'h0000_0000_0020_0000),
        .WINDOW_BASE(WINDOW)
    ) u_port (
        .clk(clk), .rst_n(rst_n),
        .reg_sel(reg_sel), .reg_wen(reg_wen), .reg_idx(reg_idx),
        .reg_wdata(reg_wdata), .reg_rdata(reg_rdata),
        .lk_rq_valid(lk_rq_valid), .lk_rq_ready(lk_rq_ready),
        .lk_rq_addr(lk_rq_addr), .lk_rq_wdata(lk_rq_wdata),
        .lk_rq_wen(lk_rq_wen), .lk_rq_size(lk_rq_size),
        .lk_rq_len(lk_rq_len), .lk_rq_cancel(lk_rq_cancel),
        .lk_rs_valid(lk_rs_valid), .lk_rs_ready(lk_rs_ready),
        .lk_rs_rdata(lk_rs_rdata), .lk_rs_code(lk_rs_code),
        .lk_rs_last(lk_rs_last),
        .lk_dbt_valid(lk_dbt_valid), .lk_dbt_ready(lk_dbt_ready),
        .lk_dbt_src(lk_dbt_src),
        .lk_dbr_valid(lk_dbr_valid), .lk_dbr_ready(lk_dbr_ready),
        .lk_dbr_dst(lk_dbr_dst),
        .lk_wq_valid(lk_wq_valid), .lk_wq_ready(lk_wq_ready),
        .lk_wq_addr(lk_wq_addr), .lk_wq_data(lk_wq_data),
        .lk_wq_len(lk_wq_len), .lk_wq_zeros(lk_wq_zeros),
        .lk_wq_cancel(lk_wq_cancel),
        .lk_wa_valid(lk_wa_valid), .lk_wa_ready(lk_wa_ready),
        .lk_wa_code(lk_wa_code),
        .bw_valid(tl_valid && tl_port == 8'd0), .bw_ready(tl_ready),
        .bw_addr(tl_addr), .bw_data(tl_data),
        .bw_len(tl_len), .bw_zeros(tl_zeros),
        .bw_cancel(tl_cancel && tl_port == 8'd0),
        .bw_done(tl_done), .bw_error(tl_error),
        .bw_cancel_done(tl_cancel_done),
        .sb_present(sb_present), .sb_rst_n(sb_rst_n),
        .sb_stop_req(sb_stop_req), .sb_stopped(sb_stopped),
        .sb_ready(sb_ready), .sb_id_req(sb_id_req),
        .sb_id_index(sb_id_index), .sb_id_ack(sb_id_ack),
        .sb_id_data(sb_id_data), .sb_boot_addr(sb_boot_addr),
        .sb_boot_len(sb_boot_len), .sb_boot_arg(sb_boot_arg),
        .m_req(m_req), .m_addr(m_addr), .m_wdata(m_wdata), .m_wen(m_wen),
        .m_size(m_size), .m_burst_len(m_burst_len),
        .m_burst_wdata(m_burst_wdata), .m_ack(m_ack), .m_last(m_last),
        .m_error(m_error), .m_rdata(m_rdata),
        .m_weight(m_weight), .m_bwlimit(m_bwlimit),
        .mb_db_valid(mb_db_valid), .mb_db_src(mb_db_src),
        .mb_take_valid(mb_take_valid), .mb_take_src(mb_take_src),
        .mb_send_valid(mb_send_valid), .mb_send_dst(mb_send_dst)
    );

    logic [1:0]    st_req = 2'b00, st_cancel = 2'b00, st_finish = 2'b00;
    logic [63:0]   st_base = 64'd0;
    logic [3:0]    st_ew = 4'd0;
    logic [2047:0] st_image = '0;
    logic [1:0]    st_done;
    logic [5:0]    st_fault;
    logic [127:0]  st_fault_addr;

    mp64_tacc_transfer #(
        .SOURCE_COUNT(2), .OWNER_BITS(1), .TOKEN_BITS(8)
    ) u_stage (
        .clk(clk), .rst(!rst_n),
        .req(st_req), .req_store(2'b11), .req_ext(2'b00), .req_link(2'b11),
        .req_port(16'd0), .req_base({64'd0, st_base}),
        .req_format_ew({4'd0, st_ew}), .req_token(16'h005A),
        .req_store_image({2048'd0, st_image}), .req_cancel(st_cancel),
        .finish(st_finish),
        .port_ack(2'b00), .port_error(2'b00), .port_fault_addr(128'd0),
        .tile_rdata(512'd0), .ext_rdata(512'd0), .port_cancel_done(2'b00),
        .beat_req(), .beat_ext(), .beat_addr(), .beat_wen(), .beat_wdata(),
        .port_cancel(), .stall_cycle(),
        .done(st_done), .response_token(), .response_fault(st_fault),
        .response_fault_addr(st_fault_addr), .result_image(),
        .link_valid(tl_valid), .link_ready(tl_ready), .link_port(tl_port),
        .link_addr(tl_addr), .link_data(tl_data), .link_len(tl_len),
        .link_zeros(tl_zeros), .link_cancel(tl_cancel),
        .link_done(tl_done), .link_error(tl_error),
        .link_cancel_done(tl_cancel_done)
    );

    logic        mb_req = 1'b0, mb_wen = 1'b0;
    logic [11:0] mb_addr = 12'd0;
    logic [7:0]  mb_wdata = 8'd0, mb_rdata;
    logic [7:0]  mb_requester = 8'd0;
    logic [15:0] ipi_out, ef_out;

    mp64_mailbox #(
        .N_CORES(4), .N_GLOBAL_CORES(16), .N_PORTS(1), .PORT_ID_BASE(PORT_ID)
    ) u_mailbox (
        .clk(clk), .rst_n(rst_n),
        .req(mb_req), .addr(mb_addr), .wdata(mb_wdata), .wen(mb_wen),
        .rdata(mb_rdata), .ack(),
        .requester_valid(1'b1), .requester_id(mb_requester),
        .ipi_out(ipi_out),
        .csr_ipi_wen(4'd0), .csr_ipi_addr(32'd0), .csr_ipi_wdata(256'd0),
        .csr_ipi_rdata(),
        .port_send_valid(mb_send_valid), .port_send_dst(mb_send_dst),
        .port_take_valid(mb_take_valid), .port_take_src(mb_take_src),
        .port_db_valid(mb_db_valid), .port_db_src(mb_db_src),
        .ef_out(ef_out)
    );

    logic         xm_req, xm_wen, xm_ack, xm_error, xm_last;
    logic [63:0]  xm_addr, xm_wdata, xm_rdata;
    logic [1:0]   xm_size;
    logic [3:0]   xm_burst_len;
    logic [511:0] xm_burst_wdata;
    logic [1:0]   xc_ack, xc_error, xc_last;

    mp64_extmem_arb #(.N_CLIENTS(2), .CLIENT_BITS(1)) u_arb (
        .clk(clk), .rst_n(rst_n),
        .c_req({m_req, 1'b0}), .c_addr({m_addr, 64'd0}),
        .c_wdata({m_wdata, 64'd0}), .c_wen({m_wen, 1'b0}),
        .c_size({m_size, 2'd0}),
        .c_burst_len({m_burst_len, 4'd1}),
        .c_burst_wdata({m_burst_wdata, 512'd0}),
        .c_ack(xc_ack), .c_last(xc_last), .c_error(xc_error),
        .c_rdata(m_rdata),
        .c_weight({m_weight, 8'd1}), .c_bwlimit({m_bwlimit, 16'd0}),
        .ext_req(xm_req), .ext_addr(xm_addr), .ext_wdata(xm_wdata),
        .ext_wen(xm_wen), .ext_size(xm_size),
        .ext_burst_len(xm_burst_len), .ext_burst_wdata(xm_burst_wdata),
        .ext_rdata(xm_rdata), .ext_ack(xm_ack), .ext_last(xm_last),
        .ext_error(xm_error)
    );
    assign m_ack   = xc_ack[1];
    assign m_last  = xc_last[1];
    assign m_error = xc_error[1];

    logic        phy_req, phy_wen, phy_cancel;
    logic [31:0] phy_addr;
    logic [63:0] phy_wdata;
    logic [3:0]  phy_burst_len;
    logic [63:0] phy_rdata = 64'd0;
    logic        phy_ack = 1'b0;

    mp64_extmem u_extmem (
        .clk(clk), .rst_n(rst_n),
        .cpu_req(xm_req), .cpu_addr(xm_addr[31:0]), .cpu_wdata(xm_wdata),
        .cpu_wen(xm_wen), .cpu_size(xm_size),
        .cpu_burst_len(xm_burst_len), .cpu_burst_wdata(xm_burst_wdata),
        .cpu_rdata(xm_rdata), .cpu_ack(xm_ack), .cpu_last(xm_last),
        .cpu_error(xm_error),
        .tile_req(1'b0), .tile_addr(32'd0), .tile_wdata(512'd0),
        .tile_wen(1'b0), .tile_cancel(1'b0), .tile_accept(), .tile_rdata(),
        .tile_ack(), .tile_error(), .tile_fault_addr(), .tile_word_done(),
        .phy_req(phy_req), .phy_addr(phy_addr), .phy_wdata(phy_wdata),
        .phy_wen(phy_wen), .phy_ready(1'b1), .phy_rdata(phy_rdata),
        .phy_ack(phy_ack), .phy_error(1'b0), .phy_cancel(phy_cancel),
        .phy_cancel_done(phy_cancel), .phy_burst_len(phy_burst_len)
    );

    // MegaPad 1 MiB burst-capable external-memory PHY (0x0010_0000..0x001F_FFFF)
    logic [63:0] xmem [0:131071];
    localparam logic [1:0] PHY_IDLE = 2'd0, PHY_WR_IN = 2'd1, PHY_LAT = 2'd2, PHY_ACK = 2'd3;
    logic [1:0]  phy_st = PHY_IDLE;
    logic [3:0]  pcnt, p_len, p_beat;
    logic [31:0] p_addr;
    logic        p_wen;
    int          phy_launches      = 0;
    int          phy_burst8_reads  = 0;
    int          phy_burst8_writes = 0;

    always_ff @(posedge clk) begin
        phy_ack <= 1'b0;
        if (!rst_n || phy_cancel) begin
            phy_st <= PHY_IDLE;
        end else begin
            case (phy_st)
                PHY_IDLE: begin
                    if (phy_req) begin
                        automatic logic [3:0] eff_len = (phy_burst_len == 4'd0) ? 4'd1 : phy_burst_len;
                        p_addr       <= phy_addr;
                        p_wen        <= phy_wen;
                        p_len        <= eff_len;
                        phy_launches <= phy_launches + 1;
                        if (eff_len == 4'd8) begin
                            if (phy_wen) phy_burst8_writes <= phy_burst8_writes + 1;
                            else         phy_burst8_reads  <= phy_burst8_reads + 1;
                        end
                        if (phy_wen) begin
                            xmem[phy_addr[19:3]] <= phy_wdata;
                            if (eff_len <= 4'd1) begin
                                pcnt   <= 4'd2;
                                p_beat <= 4'd0;
                                phy_st <= PHY_LAT;
                            end else begin
                                p_beat <= 4'd1;
                                phy_st <= PHY_WR_IN;
                            end
                        end else begin
                            pcnt   <= 4'd2;
                            p_beat <= 4'd0;
                            phy_st <= PHY_LAT;
                        end
                    end
                end
                PHY_WR_IN: begin
                    if (phy_req) begin
                        xmem[phy_addr[19:3]] <= phy_wdata;
                        if (p_beat + 4'd1 >= p_len) begin
                            pcnt   <= 4'd2;
                            p_beat <= 4'd0;
                            phy_st <= PHY_LAT;
                        end else begin
                            p_beat <= p_beat + 4'd1;
                        end
                    end
                end
                PHY_LAT: begin
                    if (pcnt == 4'd0) begin
                        phy_ack <= 1'b1;
                        if (!p_wen)
                            phy_rdata <= xmem[p_addr[19:3]];
                        if (p_len <= 4'd1) begin
                            phy_st <= PHY_IDLE;
                        end else begin
                            p_beat <= 4'd1;
                            phy_st <= PHY_ACK;
                        end
                    end else begin
                        pcnt <= pcnt - 4'd1;
                    end
                end
                PHY_ACK: begin
                    phy_ack <= 1'b1;
                    if (!p_wen)
                        phy_rdata <= xmem[p_addr[19:3] + {13'd0, p_beat}];
                    if (p_beat + 4'd1 >= p_len)
                        phy_st <= PHY_IDLE;
                    else
                        p_beat <= p_beat + 4'd1;
                end
            endcase
        end
    end

    // ------------------------------------------------------------------
    // LM-1 Full 2-Cluster Leviathan Chiplet Top (lm1_chiplet_top)
    // ------------------------------------------------------------------
    logic                 lpddr_req_valid, lpddr_req_ready;
    logic [1:0]           lpddr_req_src_ep, lpddr_req_vc;
    mem_op_t              lpddr_req_op;
    logic [XLEN-1:0]      lpddr_req_addr, lpddr_req_wdata, lpddr_req_cmp;
    logic [XLEN/8-1:0]    lpddr_req_be;
    logic [3:0]           lpddr_req_burst_len;
    logic                 lpddr_req_burst_last;
    logic [7:0]           lpddr_req_tag;

    logic                 lpddr_resp_valid, lpddr_resp_ready;
    logic [1:0]           lpddr_resp_dst_ep, lpddr_resp_vc;
    logic [7:0]           lpddr_resp_tag;
    logic [XLEN-1:0]      lpddr_resp_data;
    logic                 lpddr_resp_last, lpddr_resp_err;

    logic                 core_rst_n, boot_done, boot_failed, stop_req;
    logic [63:0]          boot_addr, boot_len, boot_arg;
    logic                 runtime_ready = 1'b0, runtime_stopped = 1'b0;

    logic                 lend_valid = 1'b0, lend_ready, lend_write = 1'b0;
    logic [7:0]           lend_index = 8'd0, lend_ranges;
    logic [63:0]          lend_base = 64'd0, lend_limit = 64'd0;

    logic [TILES_PER_CLUSTER-1:0] c0_tile_halted, c1_tile_halted;
    logic [TILES_PER_CLUSTER-1:0] c0_ext_en = '0, c0_ext_we = '0;
    logic [TILES_PER_CLUSTER-1:0] c1_ext_en = '0, c1_ext_we = '0;
    logic [TILE_MEM_LOG2-1:0]     c0_ext_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]              c0_ext_wdata [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]              c0_ext_rdata [0:TILES_PER_CLUSTER-1];
    logic [REG_IDX_W-1:0]         c0_dbg_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]              c0_dbg_data  [0:TILES_PER_CLUSTER-1];
    logic [TILE_MEM_LOG2-1:0]     c1_ext_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]              c1_ext_wdata [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]              c1_ext_rdata [0:TILES_PER_CLUSTER-1];
    logic [REG_IDX_W-1:0]         c1_dbg_addr  [0:TILES_PER_CLUSTER-1];
    logic [XLEN-1:0]              c1_dbg_data  [0:TILES_PER_CLUSTER-1];

    lm1_chiplet_top #(
        .NUM_CLUSTERS      (2),
        .TILES_PER_CLUSTER (TILES_PER_CLUSTER),
        .TILE_MEM_LOG2     (TILE_MEM_LOG2),
        .CLUSTER_MEM_LOG2  (CLUSTER_MEM_LOG2),
        .LPDDR_MEM_LOG2    (LPDDR_MEM_LOG2),
        .XBAR_LATENCY      (4),
        .NOC_MAX_DEFER     (8),
        .LINK_RANGES       (2),
        .BOOT_LOAD_BASE    (ADDR_CL0_SRAM_BASE)
    ) u_chiplet (
        .clk                  (clk),
        .por_n                (rst_n),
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
        .ctrl_noc_req_valid      (1'b0),
        .ctrl_noc_req_ready      (),
        .ctrl_noc_req_vc         (NOC_VC_CTRL),
        .ctrl_noc_req_op         (MEM_READ),
        .ctrl_noc_req_addr       ('0),
        .ctrl_noc_req_wdata      ('0),
        .ctrl_noc_req_cmp        ('0),
        .ctrl_noc_req_be         (8'hFF),
        .ctrl_noc_req_burst_len  (4'd1),
        .ctrl_noc_req_burst_last (1'b1),
        .ctrl_noc_req_tag        ('0),
        .ctrl_noc_resp_valid     (),
        .ctrl_noc_resp_ready     (1'b1),
        .ctrl_noc_resp_vc        (),
        .ctrl_noc_resp_tag       (),
        .ctrl_noc_resp_data      (),
        .ctrl_noc_resp_last      (),
        .ctrl_noc_resp_err       (),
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

    // ------------------------------------------------------------------
    // Behavioral EP2 Private LPDDR4X/5 Responder
    // ------------------------------------------------------------------
    localparam int LPDDR_WORDS = 1 << LPDDR_MEM_LOG2;
    logic [XLEN-1:0] lpddr_mem [0:LPDDR_WORDS-1];
    typedef enum logic [1:0] { LP_IDLE, LP_DELAY, LP_RESP } lp_state_t;
    lp_state_t   lp_st;
    logic [3:0]  lp_cnt;
    logic [1:0]  lp_dst_ep, lp_vc;
    logic [7:0]  lp_tag;
    logic [63:0] lp_data;

    assign lpddr_req_ready   = (lp_st == LP_IDLE);
    assign lpddr_resp_valid  = (lp_st == LP_RESP);
    assign lpddr_resp_dst_ep = lp_dst_ep;
    assign lpddr_resp_vc     = lp_vc;
    assign lpddr_resp_tag    = lp_tag;
    assign lpddr_resp_data   = lp_data;
    assign lpddr_resp_last   = 1'b1;
    assign lpddr_resp_err    = 1'b0;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            lp_st     <= LP_IDLE;
            lp_cnt    <= 4'd0;
            lp_dst_ep <= 2'd0;
            lp_vc     <= 2'd0;
            lp_tag    <= 8'd0;
            lp_data   <= 64'd0;
        end else begin
            case (lp_st)
                LP_IDLE: begin
                    if (lpddr_req_valid && lpddr_req_ready) begin
                        automatic logic [LPDDR_MEM_LOG2-1:0] wi = lpddr_req_addr[LPDDR_MEM_LOG2+2:3];
                        automatic logic [XLEN-1:0] cur_w = lpddr_mem[wi];
                        lp_dst_ep <= lpddr_req_src_ep;
                        lp_vc     <= lpddr_req_vc;
                        lp_tag    <= lpddr_req_tag;
                        if (lpddr_req_op == MEM_READ) begin
                            lp_data <= cur_w;
                            lp_cnt  <= 4'd2;
                            lp_st   <= LP_DELAY;
                        end else if (lpddr_req_op == MEM_WRITE) begin
                            for (int b = 0; b < 8; b++)
                                if (lpddr_req_be[b])
                                    lpddr_mem[wi][b*8 +: 8] <= lpddr_req_wdata[b*8 +: 8];
                            if (lpddr_req_burst_last) begin
                                lp_data <= 64'd0;
                                lp_cnt  <= 4'd2;
                                lp_st   <= LP_DELAY;
                            end
                        end else begin
                            lp_data <= cur_w;
                            if (atomic_stores(lpddr_req_op, cur_w, lpddr_req_wdata, lpddr_req_cmp))
                                lpddr_mem[wi] <= atomic_value(lpddr_req_op, cur_w, lpddr_req_wdata);
                            lp_cnt <= 4'd2;
                            lp_st  <= LP_DELAY;
                        end
                    end
                end
                LP_DELAY: begin
                    if (lp_cnt == 4'd0) lp_st <= LP_RESP;
                    else                lp_cnt <= lp_cnt - 4'd1;
                end
                LP_RESP: begin
                    if (lpddr_resp_ready) lp_st <= LP_IDLE;
                end
                default: lp_st <= LP_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // MegaPad host register, mailbox, lend, and TACC.STORE helpers
    // ------------------------------------------------------------------
    localparam logic [3:0] R_CTRL = 4'h0, R_STATUS = 4'h1, R_FAULT_ADDR = 4'h2;
    localparam logic [3:0] R_FAULT_INFO = 4'h3, R_RANGE_SEL = 4'h4;
    localparam logic [3:0] R_RANGE_BASE = 4'h5, R_RANGE_LIM = 4'h6;
    localparam logic [3:0] R_RANGE_RTS = 4'h7, R_ID_INDEX = 4'h9;
    localparam logic [3:0] R_ID_DATA = 4'hA, R_BOOT_ADDR = 4'hB;
    localparam logic [3:0] R_BOOT_LEN = 4'hC, R_BOOT_ARG = 4'hD;

    logic [63:0] rd, idw;
    task automatic reg_write(input logic [3:0] idx, input logic [63:0] data);
        @(negedge clk);
        reg_sel = 1'b1; reg_wen = 1'b1; reg_idx = idx; reg_wdata = data;
        @(negedge clk);
        reg_sel = 1'b0; reg_wen = 1'b0;
    endtask

    task automatic reg_read(input logic [3:0] idx);
        @(negedge clk);
        reg_sel = 1'b1; reg_wen = 1'b0; reg_idx = idx;
        #1;
        rd = reg_rdata;
        reg_sel = 1'b0;
    endtask

    task automatic lend(input logic [2:0] idx, input logic [63:0] base,
                        input logic [63:0] limit, input logic [1:0] rights);
        reg_write(R_RANGE_SEL,  {61'd0, idx});
        reg_write(R_RANGE_BASE, base);
        reg_write(R_RANGE_LIM,  limit);
        reg_write(R_RANGE_RTS,  {62'd0, rights});
    endtask

    task automatic read_identity(input logic [7:0] index);
        int g = 0;
        reg_write(R_ID_INDEX, {56'd0, index});
        reg_read(R_STATUS);
        while (!rd[5] && g < 100) begin
            reg_read(R_STATUS);
            g++;
        end
        reg_read(R_ID_DATA);
        idw = rd;
    endtask

    task automatic mbox_write(input logic [7:0] core, input logic [3:0] off,
                              input logic [7:0] data);
        @(negedge clk);
        mb_req = 1'b1; mb_wen = 1'b1; mb_requester = core;
        mb_addr = {8'h50, off}; mb_wdata = data;
        @(negedge clk);
        mb_req = 1'b0; mb_wen = 1'b0;
    endtask

    task automatic lm1_lend(input logic [7:0] idx, input logic [63:0] base,
                            input logic [63:0] limit, input logic wr);
        int g = 0;
        @(negedge clk);
        lend_valid = 1'b1; lend_index = idx; lend_base = base;
        lend_limit = limit; lend_write = wr;
        #1;
        while (!lend_ready && g < 2000) begin
            @(negedge clk); #1; g++;
        end
        @(negedge clk);
        lend_valid = 1'b0;
    endtask

    function automatic logic [2047:0] image_of(input logic [7:0] seed);
        logic [2047:0] v;
        for (int w = 0; w < 32; w++)
            v[w*64 +: 64] = {seed, 8'(w), 16'h7ACC, 32'(w * 7 + 1)};
        return v;
    endfunction

    logic       s_done;
    logic [2:0] s_fault;
    task automatic tacc_store(input logic [63:0] dst, input logic [3:0] ew,
                              input logic [2047:0] img);
        int g = 0;
        s_done = 1'b0;
        @(negedge clk);
        st_base = dst; st_ew = ew; st_image = img; st_req[0] = 1'b1;
        #1;
        while (g < 4000) begin
            if (st_done[0]) begin
                s_done  = 1'b1;
                s_fault = st_fault[2:0];
                break;
            end
            @(negedge clk); #1; g++;
        end
        @(negedge clk);
        st_finish[0] = s_done;
        st_req[0]    = 1'b0;
        @(negedge clk);
        st_finish[0] = 1'b0;
    endtask

    // ------------------------------------------------------------------
    // Instruction encoding helpers & per-tile programs
    // ------------------------------------------------------------------
    function automatic logic [31:0] enc_r(
        input opcode_t op, input int rd_i, input int rs1, input int rs2, input int fn
    );
        return {op, 5'(rd_i), 5'(rs1), 5'(rs2), 5'(fn), 6'd0};
    endfunction

    function automatic logic [31:0] enc_i(
        input opcode_t op, input int rd_i, input int rs1, input int imm16
    );
        return {op, 5'(rd_i), 5'(rs1), 16'(imm16)};
    endfunction

    function automatic logic [31:0] enc_s(
        input opcode_t op, input int rs, input int rt, input int fld
    );
        return {op, 5'(rs), 5'(rt), 5'(fld), 11'd0};
    endfunction

    function automatic logic [31:0] enc_x(input opcode_t op, input int raw26);
        return {op, 26'(raw26)};
    endfunction

    function automatic int qdesc(input int tile, input int q);
        return (tile * 4 + q) << 1;
    endfunction

    localparam int TILE_WORDS = 1 << TILE_MEM_LOG2;
    logic [63:0] img [0:3][0:TILE_WORDS-1];

    task automatic put_u32(input int tile, input int byte_addr, input logic [31:0] insn);
        automatic int wi = byte_addr >> 3;
        if (byte_addr[2]) img[tile][wi][63:32] = insn;
        else              img[tile][wi][31:0]  = insn;
    endtask

    task automatic put_u64(input int tile, input int byte_addr, input logic [63:0] val);
        img[tile][byte_addr >> 3] = val;
    endtask

    task automatic build_programs();
        int pc;
        for (int t = 0; t < 4; t++)
            for (int i = 0; i < TILE_WORDS; i++)
                img[t][i] = 64'd0;

        // ===========================================================
        // CLUSTER 0, TILE 0 (Global Tile ID 0)
        // ===========================================================
        put_u64(0, 16'h1000, ADDR_CL0_SRAM_BASE);                     // +0x00: Cl0 SRAM (boot load)
        put_u64(0, 16'h1008, ADDR_CL0_SRAM_BASE + 64'h0400);          // +0x08: Cl0 lent TACC Image A
        put_u64(0, 16'h1010, ADDR_CL0_SRAM_BASE + 64'h0600);          // +0x10: Cl0 GC copy src (64B)
        put_u64(0, 16'h1018, 64'h0000_0000_0010_8000);                // +0x18: MegaPad lent RW base
        put_u64(0, 16'h1020, 64'h0000_0000_0010_8100);                // +0x20: MegaPad lent GC dst (64B)
        put_u64(0, 16'h1028, 64'h0000_0000_0010_4008);                // +0x28: MegaPad RO boot word 1
        put_u64(0, 16'h1030, 64'h1122_3344_5566_7788);                // +0x30: pattern
        put_u64(0, 16'h1038, 64'h0000_0000_DEAD_C0DE);                // +0x38: STW value
        put_u64(0, 16'h1040, make_header(HDR_VECTOR, 16'd7, 32'h55)); // +0x40: 8-word vector header

        pc = 0;
        put_u32(0, pc, enc_i(OP_LI, 30, 0, 16'h1000));                pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 25, 30, 16'h00));                pc += 4; // r25 = Cl0 SRAM
        put_u32(0, pc, enc_i(OP_LDR, 26, 30, 16'h08));                pc += 4; // r26 = Cl0 Image A
        put_u32(0, pc, enc_i(OP_LDR, 27, 30, 16'h10));                pc += 4; // r27 = Cl0 GC src
        put_u32(0, pc, enc_i(OP_LDR, 28, 30, 16'h18));                pc += 4; // r28 = MP lent RW
        put_u32(0, pc, enc_i(OP_LDR, 29, 30, 16'h30));                pc += 4; // r29 = pattern

        // 1. Wait for MegaPad Core 1's doorbell on Q0 (sent after both TACC.STOREs complete)
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 0)));             pc += 4;
        put_u32(0, pc, enc_i(OP_RECV, 3, 24, 0));                     pc += 4; // r3 = fixnum(1)

        // 2. Read boot words 0 & 15 and TACC.STORE Image A words 0 & 31 from Cluster 0 SRAM
        put_u32(0, pc, enc_i(OP_LDR, 1, 25, 0));                      pc += 4; // r1 = boot[0]
        put_u32(0, pc, enc_i(OP_LDR, 2, 25, 120));                    pc += 4; // r2 = boot[15]
        put_u32(0, pc, enc_i(OP_LDR, 4, 26, 0));                      pc += 4; // r4 = img_a[0]
        put_u32(0, pc, enc_i(OP_LDR, 5, 26, 248));                    pc += 4; // r5 = img_a[31]

        // 3. Narrow BE stores + FAA + CAS.TAGGED into MegaPad lent memory (0x0010_8000 / +0x10)
        put_u32(0, pc, enc_i(OP_STR, 28, 29, 0));                     pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h00FE));                pc += 4;
        put_u32(0, pc, enc_i(OP_STB, 28, 23, 2));                     pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 23, 30, 16'h38));                pc += 4;
        put_u32(0, pc, enc_i(OP_STW, 28, 23, 4));                     pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 6, 28, 0));                      pc += 4; // r6 = DEADC0DE_55FE7788

        put_u32(0, pc, enc_i(OP_LI, 24, 0, 16'h10));                  pc += 4;
        put_u32(0, pc, enc_r(OP_ARITH_RAW, 24, 28, 24, FUNC_ADD));    pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 12 << 1));                 pc += 4;
        put_u32(0, pc, enc_r(OP_FAA_FENCE, 21, 24, 23, 0));           pc += 4; // 0 -> fixnum(12)
        put_u32(0, pc, enc_i(OP_LI, 21, 0, 99 << 1));                 pc += 4;
        put_u32(0, pc, enc_r(OP_CAS_TAGGED, 19, 24, 23, 21));         pc += 4; // 12 -> 99
        put_u32(0, pc, enc_i(OP_LDR, 7, 24, 0));                      pc += 4; // r7 = fixnum(99)

        // 4. 64-byte (8-word) Cluster 0 GC ENQ.COPY -> MegaPad lent memory (0x0010_8100)
        put_u32(0, pc, enc_i(OP_LDR, 23, 30, 16'h20));                pc += 4; // r23 = 0x0010_8100
        put_u32(0, pc, enc_i(OP_LDR, 21, 30, 16'h40));                pc += 4; // vector hdr (size=7)
        put_u32(0, pc, enc_i(OP_STR, 27, 21, 0));                     pc += 4;
        for (int k = 1; k <= 7; k++) begin
            put_u32(0, pc, enc_i(OP_LI, 21, 0, (2000 + k) << 1));     pc += 4;
            put_u32(0, pc, enc_i(OP_STR, 27, 21, k * 8));             pc += 4;
        end
        put_u32(0, pc, enc_i(OP_LI, 18, 0, 64));                      pc += 4; // 64 bytes
        put_u32(0, pc, enc_r(OP_ENQ_COPY, 18, 27, 23, 0));            pc += 4;
        put_u32(0, pc, enc_i(OP_ENQ_COMPACT, 0, 0, FUNC_AWAIT_ENGINE)); pc += 4;
        put_u32(0, pc, enc_i(OP_LDR, 8, 23, 8));                      pc += 4; // r8 = fixnum(2001)

        // 5. Release Cluster 1 Tile 2 & Tile 3, wait for both replies
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(2, 0)));             pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 1 << 1));                  pc += 4;
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                    pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(3, 0)));             pc += 4;
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                    pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 2)));             pc += 4;
        put_u32(0, pc, enc_i(OP_RECV, 9, 24, 0));                     pc += 4; // ack from Tile 2
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 3)));             pc += 4;
        put_u32(0, pc, enc_i(OP_RECV, 10, 24, 0));                    pc += 4; // ack from Tile 3

        // 6. Attempt illegal write into MegaPad's read-only boot image (0x0010_4008)
        put_u32(0, pc, enc_i(OP_LDR, 24, 30, 16'h28));                pc += 4; // 0x0010_4008 (RO!)
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 16'h7777));                pc += 4;
        put_u32(0, pc, enc_i(OP_STR, 24, 23, 0));                     pc += 4; // refused by mp64_chiplet_port!

        // 7. Ring outbound doorbell to MegaPad Core 2 via Tile 0 Q1
        put_u32(0, pc, enc_i(OP_LI, 24, 0, qdesc(0, 1)));             pc += 4;
        put_u32(0, pc, enc_i(OP_LI, 23, 0, 2 << 1));                  pc += 4; // fixnum(2) -> Core 2
        put_u32(0, pc, enc_s(OP_SEND, 24, 23, 0));                    pc += 4;
        put_u32(0, pc, enc_x(OP_HALT_NOP, 0));                        pc += 4;

        // ===========================================================
        // CLUSTER 0, TILE 1 (Global Tile ID 1) — concurrent EP2 LPDDR check
        // ===========================================================
        put_u64(1, 16'h1000, ADDR_LPDDR_BASE + 64'h0200);
        pc = 0;
        put_u32(1, pc, enc_i(OP_LI, 10, 0, 16'h1000));                pc += 4;
        put_u32(1, pc, enc_i(OP_LDR, 11, 10, 0));                     pc += 4;
        put_u32(1, pc, enc_i(OP_SYS_INFO, 1, SYS_TILE_ID, 0));        pc += 4;
        put_u32(1, pc, enc_i(OP_STR, 11, 1, 0));                      pc += 4;
        put_u32(1, pc, enc_i(OP_LDR, 2, 11, 0));                      pc += 4; // r2 = 1
        put_u32(1, pc, enc_x(OP_HALT_NOP, 0));                        pc += 4;

        // ===========================================================
        // CLUSTER 1, TILE 2 (Global Tile ID 2) — EP1 -> EP3 MegaPad lent memory
        // ===========================================================
        put_u64(2, 16'h1000, 64'h0000_0000_0010_8000);
        put_u64(2, 16'h1008, 64'hC102_BEEF_CAFE_0002);
        pc = 0;
        put_u32(2, pc, enc_i(OP_LI, 30, 0, 16'h1000));                pc += 4;
        put_u32(2, pc, enc_i(OP_LDR, 28, 30, 0));                     pc += 4; // 0x0010_8000
        put_u32(2, pc, enc_i(OP_LDR, 29, 30, 8));                     pc += 4; // C102_BEEF_CAFE_0002
        put_u32(2, pc, enc_i(OP_LI, 24, 0, qdesc(2, 0)));             pc += 4;
        put_u32(2, pc, enc_i(OP_RECV, 20, 24, 0));                    pc += 4; // wait for Tile 0 Go
        put_u32(2, pc, enc_i(OP_LDR, 1, 28, 0));                      pc += 4; // r1 = DEADC0DE_55FE7788
        put_u32(2, pc, enc_i(OP_STR, 28, 29, 64'h40));                pc += 4; // write MP[0x108040]
        put_u32(2, pc, enc_i(OP_LDR, 2, 28, 64'h40));                 pc += 4; // r2 = C102_BEEF_CAFE_0002
        put_u32(2, pc, enc_i(OP_LI, 24, 0, qdesc(0, 2)));             pc += 4;
        put_u32(2, pc, enc_i(OP_LI, 23, 0, 22 << 1));                 pc += 4;
        put_u32(2, pc, enc_s(OP_SEND, 24, 23, 0));                    pc += 4;
        put_u32(2, pc, enc_x(OP_HALT_NOP, 0));                        pc += 4;

        // ===========================================================
        // CLUSTER 1, TILE 3 (Global Tile ID 3) — read TACC.STORE Image B
        // ===========================================================
        put_u64(3, 16'h1000, ADDR_CL1_SRAM_BASE + 64'h0400);
        pc = 0;
        put_u32(3, pc, enc_i(OP_LI, 30, 0, 16'h1000));                pc += 4;
        put_u32(3, pc, enc_i(OP_LDR, 26, 30, 0));                     pc += 4; // Cl1 Image B base
        put_u32(3, pc, enc_i(OP_LI, 24, 0, qdesc(3, 0)));             pc += 4;
        put_u32(3, pc, enc_i(OP_RECV, 20, 24, 0));                    pc += 4; // wait for Tile 0 Go
        put_u32(3, pc, enc_i(OP_LDR, 1, 26, 0));                      pc += 4; // r1 = img_b[0]
        put_u32(3, pc, enc_i(OP_LDR, 2, 26, 248));                    pc += 4; // r2 = img_b[31]
        put_u32(3, pc, enc_i(OP_LI, 24, 0, qdesc(0, 3)));             pc += 4;
        put_u32(3, pc, enc_i(OP_LI, 23, 0, 33 << 1));                 pc += 4;
        put_u32(3, pc, enc_s(OP_SEND, 24, 23, 0));                    pc += 4;
        put_u32(3, pc, enc_x(OP_HALT_NOP, 0));                        pc += 4;
    endtask

    // ------------------------------------------------------------------
    // Main end-to-end simulation
    // ------------------------------------------------------------------
    logic [2047:0] img_a, img_b;
    logic [63:0]   r_t0 [0:31];
    logic [63:0]   r_t1 [0:31];
    logic [63:0]   r_t2 [0:31];
    logic [63:0]   r_t3 [0:31];

    initial begin
        int ncycles;
        for (int i = 0; i < 131072; i++)      xmem[i]      = 64'd0;
        for (int i = 0; i < LPDDR_WORDS; i++) lpddr_mem[i] = 64'd0;
        for (int t = 0; t < TILES_PER_CLUSTER; t++) begin
            c0_ext_addr[t] = '0; c0_ext_wdata[t] = '0; c0_dbg_addr[t] = '0;
            c1_ext_addr[t] = '0; c1_ext_wdata[t] = '0; c1_dbg_addr[t] = '0;
        end

        // Stage 16-word (128 B = 2 x 64 B bursts) boot image at 0x0010_4000
        for (int w = 0; w < 16; w++)
            xmem[17'h00800 + 17'(w)] = 64'hB007_0000_0000_0000 | 64'(w * 17 + 5);

        img_a = image_of(8'hA1);
        img_b = image_of(8'hB2);
        build_programs();

        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (6) @(posedge clk);

        $display("=== 1. Sideband identity in reset through mp64_chiplet_port ===");
        reg_read(R_STATUS);
        check("MegaPad sees LM-1 chiplet present", rd[0] == 1'b1);
        check("LM-1 is held in reset", core_rst_n == 1'b0);
        read_identity(8'd0);
        check("identity word 0 == CHIP v1", idw == 64'h4348_4950_0000_0001);
        read_identity(8'd1);
        check("identity word 1 == LM1", idw == 64'h0000_0000_0031_4D4C);

        // Load all 4 tile SRAMs while LM-1 is held in reset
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

        $display("=== 2. Boot fetch through mp64_chiplet_port + mp64_extmem (64B bursts) ===");
        lend(3'd0, 64'h0010_4000, 64'h0010_4080, 2'b01);  // boot image (RO)
        lend(3'd1, 64'h0010_8000, 64'h0010_9000, 2'b11);  // shared lent page (RW)
        reg_write(R_BOOT_ADDR, 64'h0010_4000);
        reg_write(R_BOOT_LEN,  64'd128);                  // 16 words = 2 x 64B bursts
        reg_write(R_BOOT_ARG,  64'h0010_F000);
        reg_write(R_CTRL,      64'h29);                   // ENABLE | DOORBELL_EN | BORROW_EN

        ncycles = 0;
        while (!boot_done && !boot_failed && ncycles < 10000) begin
            @(posedge clk);
            ncycles++;
        end
        check("boot fetch completed cleanly (boot_done=1, boot_failed=0)",
              boot_done && !boot_failed);
        check("boot fetch crossed mp64_extmem as two 64-byte (8-word) PHY read bursts",
              phy_burst8_reads == 2);
        check("boot_arg propagated to LM-1 chiplet", boot_arg == 64'h0010_F000);
        reg_read(R_STATUS);
        check("no request refused during boot", rd[4] == 1'b0);

        runtime_ready = 1'b1;
        repeat (2) @(negedge clk);
        reg_read(R_STATUS);
        check("MegaPad observes READY after runtime_ready", rd[2] == 1'b1);

        $display("=== 3. Real mp64_tacc_transfer TACC.STORE into Cluster 0 & Cluster 1 lent SRAM ===");
        lm1_lend(8'd0, ADDR_CL0_SRAM_BASE + 64'h0400, ADDR_CL0_SRAM_BASE + 64'h0800, 1'b1);
        lm1_lend(8'd1, ADDR_CL1_SRAM_BASE + 64'h0400, ADDR_CL1_SRAM_BASE + 64'h0800, 1'b1);

        tacc_store(WINDOW + ADDR_CL0_SRAM_BASE + 64'h0400, EW_U8, img_a);
        check("TACC.STORE into Cluster 0 lent SRAM retired cleanly", s_done && s_fault == FAULT_NONE);
        tacc_store(WINDOW + ADDR_CL1_SRAM_BASE + 64'h0400, EW_U8, img_b);
        check("TACC.STORE into Cluster 1 lent SRAM retired cleanly", s_done && s_fault == FAULT_NONE);

        $display("=== 4. Doorbell via mp64_mailbox & live 2-cluster execution against MegaPad RTL ===");
        // Ring MegaPad Core 1 -> LM-1 Cluster 0 Tile 0 Q0
        mbox_write(8'd1, 4'h8, PORT_ID);

        ncycles = 0;
        while ((c0_tile_halted != 2'b11 || c1_tile_halted != 2'b11) && ncycles < MAX_CYCLES) begin
            @(posedge clk);
            ncycles++;
        end
        repeat (16) @(negedge clk);

        check("all 4 tiles across Cluster 0 & Cluster 1 halted cleanly",
              c0_tile_halted == 2'b11 && c1_tile_halted == 2'b11);
        $display("      [joint run completed in %0d cycles; PHY launches=%0d (8w rd=%0d, 8w wr=%0d)]",
                 ncycles, phy_launches, phy_burst8_reads, phy_burst8_writes);

        for (int r = 0; r < 32; r++) begin
            r_t0[r] = u_chiplet.u_cluster0.gen_tiles[0].u_tile.u_core.u_regfile.regs[r];
            r_t1[r] = u_chiplet.u_cluster0.gen_tiles[1].u_tile.u_core.u_regfile.regs[r];
            r_t2[r] = u_chiplet.u_cluster1.gen_tiles[0].u_tile.u_core.u_regfile.regs[r];
            r_t3[r] = u_chiplet.u_cluster1.gen_tiles[1].u_tile.u_core.u_regfile.regs[r];
        end

        check("Cluster 0 Tile 0 received MegaPad Core 1 doorbell on Q0 as fixnum(1)",
              r_t0[3] == tag_fixnum(64'd1));
        check("Cluster 0 Tile 0 read boot words 0 and 15 from Cluster 0 SRAM",
              r_t0[1] == 64'hB007_0000_0000_0005 && r_t0[2] == 64'hB007_0000_0000_0104);
        check("Cluster 0 Tile 0 read TACC.STORE Image A words 0 and 31",
              r_t0[4] == img_a[63:0] && r_t0[5] == img_a[2047:1984]);
        check("Cluster 1 Tile 3 read TACC.STORE Image B words 0 and 31",
              r_t3[1] == img_b[63:0] && r_t3[2] == img_b[2047:1984]);
        check("Cluster 0 Tile 0 narrow STB/STW & FAA/CAS landed in MegaPad xmem",
              r_t0[6] == 64'hDEAD_C0DE_55FE_7788 &&
              xmem[17'h01000] == 64'hDEAD_C0DE_55FE_7788 &&
              r_t0[7] == tag_fixnum(64'd99) &&
              xmem[17'h01002] == tag_fixnum(64'd99));
        check("Cluster 0 GC ENQ.COPY 64-byte burst crossed mp64_extmem in 1 8-word PHY write burst",
              phy_burst8_writes >= 1 &&
              r_t0[8] == tag_fixnum(64'd2001) &&
              xmem[17'h01020] == make_header(HDR_VECTOR, 16'd7, 32'h55) &&
              xmem[17'h01027] == tag_fixnum(64'd2007));
        check("Cluster 1 Tile 2 read Cl0's write & wrote own word to MegaPad xmem over NoC EP1->EP3",
              r_t2[1] == 64'hDEAD_C0DE_55FE_7788 &&
              r_t2[2] == 64'hC102_BEEF_CAFE_0002 &&
              xmem[17'h01008] == 64'hC102_BEEF_CAFE_0002);
        check("Cluster 0 Tile 1 accessed private EP2 LPDDR concurrently",
              r_t1[2] == 64'd1 && lpddr_mem[13'h040] == 64'd1);

        $display("=== 5. Refused access recording & outbound doorbell via mp64_mailbox ===");
        reg_read(R_STATUS);
        check("mp64_chiplet_port latched FAULT on Tile 0 write to read-only boot image",
              rd[4] == 1'b1);
        reg_read(R_FAULT_ADDR);
        check("FAULT_ADDR recorded exact refused address 0x0010_4008",
              rd == 64'h0010_4008);
        reg_read(R_FAULT_INFO);
        check("FAULT_INFO recorded write-on-RO reason=4, wen=1",
              rd[7:4] == 4'd4 && rd[2] == 1'b1);
        check("MegaPad read-only boot word 1 in xmem was protected",
              xmem[17'h00801] == (64'hB007_0000_0000_0000 | 64'(17 + 5)));

        #1;
        check("Tile 0 Q1 outbound doorbell raised MegaPad Core 2 IPI & EF in mp64_mailbox",
              ipi_out == 16'h0004 && ef_out == 16'h0004);
        mbox_write(8'd2, 4'hA, PORT_ID);  // MBOX_ACK from Core 2
        repeat (2) @(negedge clk);
        #1;
        check("Core 2 MBOX_ACK cleared IPI & EF",
              ipi_out == 16'h0000 && ef_out == 16'h0000);

        $display("=== 6. Clean stop & reset lifecycle ===");
        reg_write(R_CTRL, 64'h2D);  // ENABLE | DOORBELL_EN | BORROW_EN | STOP_REQ
        repeat (2) @(negedge clk);
        check("LM-1 chiplet observes stop_req", stop_req == 1'b1);
        runtime_stopped = 1'b1;
        repeat (2) @(negedge clk);
        reg_read(R_STATUS);
        check("MegaPad observes STOPPED", rd[1] == 1'b1);
        runtime_ready = 1'b0; runtime_stopped = 1'b0;
        reg_write(R_CTRL, 64'h02);  // RESET_HOLD
        repeat (2) @(negedge clk);
        check("LM-1 chiplet returned cleanly to reset", core_rst_n == 1'b0);

        $display("");
        $display("=== lm1_megapad_chiplet_top_tb: %0d passed, %0d failed ===",
                 pass_count, fail_count);
        if (fail_count == 0) $display("ALL TESTS PASSED");
        else                 $display("TESTS FAILED");
        $finish;
    end

    initial begin
        #5000000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
