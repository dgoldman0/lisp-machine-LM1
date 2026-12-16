// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Cluster Crossbar
//
// Connects the cluster's tiles to port A of its shared SRAM.  Each cycle it
// grants one request, in round-robin order from the port after the last one
// granted, and its grants are the points at which the tiles' accesses to
// shared memory take their places in the cluster's one order
// (spec/05-memory-gc.md section 6.1).  A request waits at its port until it
// is granted.
//
// A request carries an operation (lm1_pkg::mem_op_t), a word address, data,
// the expected value of a CAS, the byte enables of a write, and a tag, which
// the core sets to the thread that made it.  Every request is answered at
// its own port, with its own tag, LATENCY cycles after its grant: a read,
// CAS or FAA with the word as it stood before the request, a write with
// zero.  Answers leave in grant order, and several are in flight at once,
// for one port as for several.
//
// A CAS or FAA reads its word at its grant and writes the result back in the
// next cycle, in which the crossbar grants nothing, so no access comes
// between the read and the write (spec/05-memory-gc.md section 6.2).  A
// write's byte enables reach the SRAM, so a narrow store writes only its own
// bytes.
//
// Parameters:
//   NUM_PORTS — the tiles it serves
//   LATENCY   — cycles from a grant to its answer, 1 or more.  At 1 the
//               answer comes from the SRAM's output in the cycle after the
//               grant; each cycle more adds a register stage after it.
// ============================================================================
module lm1_crossbar
    import lm1_pkg::*;
#(
    parameter int NUM_PORTS = 8,
    parameter int LATENCY   = 4
)
(
    input  logic                       clk,
    input  logic                       rst_n,

    // --- Tile request ports ---
    input  logic [NUM_PORTS-1:0]       req_valid,
    input  mem_op_t                    req_op    [0:NUM_PORTS-1],
    input  logic [XLEN-1:0]           req_addr  [0:NUM_PORTS-1],   // word address
    input  logic [XLEN-1:0]           req_wdata [0:NUM_PORTS-1],
    input  logic [XLEN-1:0]           req_cmp   [0:NUM_PORTS-1],   // CAS's expected value
    input  logic [XLEN/8-1:0]         req_be    [0:NUM_PORTS-1],   // a write's byte enables
    input  logic [THREAD_IDX_W-1:0]   req_tag   [0:NUM_PORTS-1],
    output logic [NUM_PORTS-1:0]       req_ready,                   // granted this cycle

    // --- Answers ---
    output logic [NUM_PORTS-1:0]       resp_valid,
    output logic [THREAD_IDX_W-1:0]   resp_tag  [0:NUM_PORTS-1],
    output logic [XLEN-1:0]           resp_data [0:NUM_PORTS-1],

    // --- Shared SRAM, port A ---
    output logic                       sram_en,
    output logic                       sram_we,
    output logic [XLEN/8-1:0]         sram_be,
    output logic [XLEN-1:0]           sram_addr,
    output logic [XLEN-1:0]           sram_wdata,
    input  logic [XLEN-1:0]           sram_rdata
);

    localparam int PORT_W = (NUM_PORTS > 1) ? $clog2(NUM_PORTS) : 1;

    // ---------------------------------------------------------------
    // The request granted in the cycle before.  Its answer, and a CAS's or
    // FAA's write-back, come from the SRAM's output in this cycle.
    // ---------------------------------------------------------------
    logic                    s1_valid;
    logic [PORT_W-1:0]       s1_port;
    logic [THREAD_IDX_W-1:0] s1_tag;
    mem_op_t                 s1_op;
    logic [XLEN-1:0]         s1_addr, s1_wdata, s1_cmp;

    logic s1_atomic;
    assign s1_atomic = s1_valid && (s1_op == MEM_CAS || s1_op == MEM_FAA);

    // ---------------------------------------------------------------
    // Round-robin grant, from the port after the last granted, and none in
    // an atomic's write-back cycle
    // ---------------------------------------------------------------
    logic [PORT_W-1:0] rr_ptr;
    logic [PORT_W-1:0] grant_idx;
    logic              grant_valid;

    always_comb begin
        grant_valid = 1'b0;
        grant_idx   = rr_ptr;
        for (int i = 0; i < NUM_PORTS; i++) begin
            automatic int idx = (int'(rr_ptr) + i) % NUM_PORTS;
            if (!s1_atomic && req_valid[idx] && !grant_valid) begin
                grant_valid = 1'b1;
                grant_idx   = PORT_W'(idx);
            end
        end
    end

    always_comb begin
        req_ready = '0;
        if (grant_valid)
            req_ready[grant_idx] = 1'b1;
    end

    // ---------------------------------------------------------------
    // SRAM port A: the granted request, or an atomic's write-back
    // ---------------------------------------------------------------
    logic            wb_store;
    logic [XLEN-1:0] wb_value;
    assign wb_store = s1_atomic && atomic_stores(s1_op, sram_rdata, s1_wdata, s1_cmp);
    assign wb_value = atomic_value(s1_op, sram_rdata, s1_wdata);

    always_comb begin
        if (s1_atomic) begin
            sram_en    = wb_store;
            sram_we    = wb_store;
            sram_be    = '1;
            sram_addr  = s1_addr;
            sram_wdata = wb_value;
        end else begin
            sram_en    = grant_valid;
            sram_we    = grant_valid && (req_op[grant_idx] == MEM_WRITE);
            sram_be    = req_be[grant_idx];
            sram_addr  = req_addr[grant_idx];
            sram_wdata = req_wdata[grant_idx];
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_ptr   <= '0;
            s1_valid <= 1'b0;
            s1_port  <= '0;
            s1_tag   <= '0;
            s1_op    <= MEM_READ;
            s1_addr  <= '0;
            s1_wdata <= '0;
            s1_cmp   <= '0;
        end else begin
            s1_valid <= grant_valid;
            if (grant_valid) begin
                rr_ptr   <= PORT_W'((int'(grant_idx) + 1) % NUM_PORTS);
                s1_port  <= grant_idx;
                s1_tag   <= req_tag[grant_idx];
                s1_op    <= req_op[grant_idx];
                s1_addr  <= req_addr[grant_idx];
                s1_wdata <= req_wdata[grant_idx];
                s1_cmp   <= req_cmp[grant_idx];
            end
        end
    end

    // ---------------------------------------------------------------
    // Answers: computed in the cycle after the grant, then carried through
    // LATENCY - 1 register stages to the ports
    // ---------------------------------------------------------------
    logic                    a_valid;
    logic [PORT_W-1:0]       a_port;
    logic [THREAD_IDX_W-1:0] a_tag;
    logic [XLEN-1:0]         a_data;
    assign a_valid = s1_valid;
    assign a_port  = s1_port;
    assign a_tag   = s1_tag;
    assign a_data  = (s1_op == MEM_WRITE) ? '0 : sram_rdata;

    logic                    o_valid;
    logic [PORT_W-1:0]       o_port;
    logic [THREAD_IDX_W-1:0] o_tag;
    logic [XLEN-1:0]         o_data;

    generate
        if (LATENCY <= 1) begin : g_direct
            assign o_valid = a_valid;
            assign o_port  = a_port;
            assign o_tag   = a_tag;
            assign o_data  = a_data;
        end else begin : g_stages
            logic                    p_valid [1:LATENCY-1];
            logic [PORT_W-1:0]       p_port  [1:LATENCY-1];
            logic [THREAD_IDX_W-1:0] p_tag   [1:LATENCY-1];
            logic [XLEN-1:0]         p_data  [1:LATENCY-1];

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    for (int k = 1; k < LATENCY; k++)
                        p_valid[k] <= 1'b0;
                end else begin
                    p_valid[1] <= a_valid;
                    p_port[1]  <= a_port;
                    p_tag[1]   <= a_tag;
                    p_data[1]  <= a_data;
                    for (int k = 2; k < LATENCY; k++) begin
                        p_valid[k] <= p_valid[k-1];
                        p_port[k]  <= p_port[k-1];
                        p_tag[k]   <= p_tag[k-1];
                        p_data[k]  <= p_data[k-1];
                    end
                end
            end

            assign o_valid = p_valid[LATENCY-1];
            assign o_port  = p_port[LATENCY-1];
            assign o_tag   = p_tag[LATENCY-1];
            assign o_data  = p_data[LATENCY-1];
        end
    endgenerate

    always_comb begin
        for (int i = 0; i < NUM_PORTS; i++) begin
            resp_valid[i] = o_valid && (o_port == PORT_W'(i));
            resp_tag[i]   = o_tag;
            resp_data[i]  = o_data;
        end
    end

endmodule
