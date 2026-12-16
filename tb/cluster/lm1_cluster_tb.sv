// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Cluster Testbench (SystemVerilog wrapper for Verilator)
//
// Loads a program into each of a cluster's N_TILES tiles through their
// external memory ports (+HEX0=, +HEX1=, ..., one 64-bit word per line; a
// tile given none gets a HALT), releases reset, and runs until every tile
// halts or MAX_CYCLES pass.  The crossbar answers XBAR_LATENCY cycles after
// its grant.  It then prints, for each tile:
//
//   - how often its core waited on one of its own queues, to write or to
//     read, because the message router used it;
//   - its core's cycle counter and each thread's INSTRET;
//   - every thread's registers: thread 0's as "TILE t REG rN = value",
//     thread k's as "TILE t H<k> REG rN = value";
//
// and for tile 0, how many cycles a thread of its core had a cluster access
// in flight, and in how many of those the core did not stall on memory
// (lm1_control's ctr_mem_stall_inc low): the cycles it spent running
// instructions while a thread waited (spec/03-core.md section 4.2).
// ============================================================================
module lm1_cluster_tb;
    import lm1_pkg::*;

    parameter int N_TILES          = 2;
    parameter int XBAR_LATENCY     = 4;
    parameter int TILE_MEM_LOG2    = 12;   // 4096 words, 32 KiB per tile
    parameter int CLUSTER_MEM_LOG2 = 12;
    parameter int MAX_CYCLES       = 200000;

    localparam logic [XLEN-1:0] HALT_WORD = 64'hFC00_0000_FC00_0000;  // two HALTs
    localparam int BANKED = NUM_THREADS * NREGS;

    logic clk;
    logic rst_n;

    logic [N_TILES-1:0]         tile_halted;
    logic [N_TILES-1:0]         ext_en, ext_we;
    logic [TILE_MEM_LOG2-1:0]   ext_addr  [0:N_TILES-1];
    logic [XLEN-1:0]            ext_wdata [0:N_TILES-1];
    logic [XLEN-1:0]            ext_rdata [0:N_TILES-1];
    logic [REG_IDX_W-1:0]       dbg_addr  [0:N_TILES-1];
    logic [XLEN-1:0]            dbg_data  [0:N_TILES-1];

    lm1_cluster #(
        .CLUSTER_ID(0), .TILES_PER_CLUSTER(N_TILES),
        .TILE_MEM_LOG2(TILE_MEM_LOG2), .CLUSTER_MEM_LOG2(CLUSTER_MEM_LOG2),
        .XBAR_LATENCY(XBAR_LATENCY)
    ) u_cluster (
        .clk(clk), .rst_n(rst_n),
        .tile_halted(tile_halted),
        .ext_mem_en(ext_en), .ext_mem_we(ext_we),
        .ext_mem_addr(ext_addr), .ext_mem_wdata(ext_wdata),
        .ext_mem_rdata(ext_rdata),
        .dbg_reg_addr(dbg_addr), .dbg_reg_data(dbg_data),
        .noc_tx_valid(), .noc_tx_data(), .noc_tx_ready(1'b1),
        .noc_rx_valid(1'b0), .noc_rx_data({XLEN{1'b0}}), .noc_rx_ready(),
        .dma_wr_valid(1'b0), .dma_wr_ready(), .dma_wr_addr({XLEN{1'b0}}),
        .dma_wr_data({XLEN{1'b0}}), .dma_wr_error()
    );

    initial clk = 0;
    always #5 clk = ~clk;

    logic [XLEN-1:0] img [0:N_TILES-1][0:(1<<TILE_MEM_LOG2)-1];
    logic [XLEN-1:0] one_img [0:(1<<TILE_MEM_LOG2)-1];   // $readmemh's target

    // ---------------------------------------------------------------
    // What each tile's core shows: its cycle counter, each thread's
    // INSTRET and every banked register
    // ---------------------------------------------------------------
    logic [XLEN-1:0] t_cyc     [0:N_TILES-1];
    logic [XLEN-1:0] t_instret [0:N_TILES-1][0:NUM_THREADS-1];
    logic [XLEN-1:0] t_regs    [0:N_TILES-1][0:BANKED-1];

    // Cycles in which a tile's core waited on one of its own queues because
    // the message router used it: SEND or RECV in S_SEND_WAIT or
    // S_RECV_WAIT with no remote request, which only a queue the router
    // took that cycle sends there
    int wr_collisions [0:N_TILES-1];
    int rd_collisions [0:N_TILES-1];

    generate
        for (genvar t = 0; t < N_TILES; t++) begin : g_tile
            assign t_cyc[t] = u_cluster.gen_tiles[t].u_tile.u_core.u_ctrl.cyc;
            for (genvar k = 0; k < NUM_THREADS; k++) begin : g_thread
                assign t_instret[t][k] = u_cluster.gen_tiles[t].u_tile.u_core.u_ctrl.instret[k];
            end
            for (genvar r = 0; r < BANKED; r++) begin : g_reg
                assign t_regs[t][r] = u_cluster.gen_tiles[t].u_tile.u_core.u_regfile.regs[r];
            end
            int wr = 0, rd = 0;
            always_ff @(posedge clk) begin
                if (rst_n) begin
                    if (u_cluster.gen_tiles[t].u_tile.u_core.u_ctrl.state.name() == "S_SEND_WAIT" &&
                        !u_cluster.gen_tiles[t].u_tile.u_core.u_ctrl.rmq_req)
                        wr <= wr + 1;
                    if (u_cluster.gen_tiles[t].u_tile.u_core.u_ctrl.state.name() == "S_RECV_WAIT" &&
                        !u_cluster.gen_tiles[t].u_tile.u_core.u_ctrl.rmq_req)
                        rd <= rd + 1;
                end
            end
            assign wr_collisions[t] = wr;
            assign rd_collisions[t] = rd;
        end
    endgenerate

    // Tile 0: cycles a thread of its core has a cluster access in flight,
    // and the cycles of those in which the core does not stall on memory
    int waiting_cycles, busy_cycles;

    always_ff @(posedge clk) begin
        if (rst_n) begin
            if (!tile_halted[0] &&
                u_cluster.gen_tiles[0].u_tile.u_core.u_lsu.rec_busy != '0) begin
                waiting_cycles <= waiting_cycles + 1;
                if (!u_cluster.gen_tiles[0].u_tile.u_core.u_ctrl.ctr_mem_stall_inc)
                    busy_cycles <= busy_cycles + 1;
            end
        end
    end

    initial begin
        int unsigned ncycles;
        string hex;

        rst_n = 0;
        ext_en = '0;
        ext_we = '0;
        waiting_cycles = 0;
        busy_cycles = 0;
        for (int t = 0; t < N_TILES; t++) begin
            ext_addr[t]  = '0;
            ext_wdata[t] = '0;
            dbg_addr[t]  = '0;
            for (int i = 0; i < (1 << TILE_MEM_LOG2); i++)
                one_img[i] = '0;
            if ($value$plusargs($sformatf("HEX%0d=%%s", t), hex))
                $readmemh(hex, one_img);
            else
                one_img[0] = HALT_WORD;
            for (int i = 0; i < (1 << TILE_MEM_LOG2); i++)
                img[t][i] = one_img[i];
        end

        repeat (2) @(negedge clk);
        ext_en = '1;
        ext_we = '1;
        for (int i = 0; i < (1 << TILE_MEM_LOG2); i++) begin
            for (int t = 0; t < N_TILES; t++) begin
                ext_addr[t]  = i[TILE_MEM_LOG2-1:0];
                ext_wdata[t] = img[t][i];
            end
            @(negedge clk);
        end
        ext_en = '0;
        ext_we = '0;

        repeat (2) @(negedge clk);
        rst_n = 1;

        ncycles = 0;
        while (tile_halted != '1 && ncycles < MAX_CYCLES) begin
            @(posedge clk);
            ncycles++;
        end
        @(negedge clk);

        if (tile_halted == '1)
            $display("CLUSTER halted after %0d cycles", ncycles);
        else
            $display("TIMEOUT after %0d cycles (halted %b)", ncycles, tile_halted);
        $display("TILE 0 WAITING %0d BUSY %0d", waiting_cycles, busy_cycles);
        for (int t = 0; t < N_TILES; t++) begin
            $display("TILE %0d COLLISIONS write %0d read %0d", t,
                     wr_collisions[t], rd_collisions[t]);
            $display("TILE %0d CYCLE = %0d INSTRET = %0d %0d %0d %0d", t, t_cyc[t],
                     t_instret[t][0], t_instret[t][1], t_instret[t][2], t_instret[t][3]);
            for (int i = 0; i < NREGS; i++)
                $display("TILE %0d REG r%0d = %016h", t, i, t_regs[t][i]);
            for (int k = 1; k < NUM_THREADS; k++)
                for (int i = 0; i < NREGS; i++)
                    $display("TILE %0d H%0d REG r%0d = %016h", t, k, i, t_regs[t][k*NREGS + i]);
        end
        $finish;
    end

endmodule
