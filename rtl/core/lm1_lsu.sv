// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Load/Store Unit
//
// Carries the control unit's memory accesses to the two memories a core
// reaches (spec/05-memory-gc.md section 6): its tile's own SRAM, at the word
// addresses below 2^MEM_DEPTH_LOG2, and its cluster's shared SRAM, through
// the crossbar, at every address above.
//
//   - Own SRAM: one access at a time, answered in the cycle after it is
//     taken.  CAS.TAGGED and FAA read their word and, in the answering
//     cycle, write the result back by lm1_pkg's atomic rule, so no access
//     comes between.
//   - Cluster: a request waits in the core's one request register until the
//     crossbar grants it, and the crossbar answers it with the tag of the
//     thread that made it.  Each thread has one cluster access in flight at
//     most, and its answer waits in the thread's record until the control
//     unit takes it, so several threads' accesses can be in flight at once.
//
// Every access is answered, a store's included, and the control unit issues
// a thread's next access only after it has taken the answer to the last, so
// each thread's accesses take effect in its program order.
//
// A narrow store sends its value in every lane of the word, with the byte
// enables of its own lanes; a narrow load extracts and zero-extends its
// lanes from the word it reads.
// ============================================================================
module lm1_lsu
    import lm1_pkg::*;
#(
    parameter int MEM_DEPTH_LOG2 = 16
)
(
    input  logic                       clk,
    input  logic                       rst_n,

    // Request from the control unit, for thread `thread`
    input  logic                       req_valid,
    input  logic [3:0]                 req_op,       // LSU_OP_*
    input  logic [XLEN-1:0]           req_addr,     // byte address
    input  logic [XLEN-1:0]           req_wdata,    // store data; CAS's new value; FAA's delta
    input  logic [XLEN-1:0]           req_cmp,      // CAS's expected value
    input  logic [THREAD_IDX_W-1:0]   thread,       // the thread the control unit runs
    output logic                       req_ready,    // the access is taken this cycle

    // Answer to the control unit, for thread `thread`
    output logic                       resp_valid,
    output logic [XLEN-1:0]           resp_rdata,
    output logic [ILEN-1:0]           resp_inst,    // IFETCH: the instruction
    input  logic                       resp_take,    // the control unit takes an answer offered now
    output logic                       remote,       // the thread's access is in flight at the cluster
    output logic [NUM_THREADS-1:0]     answered,     // threads whose cluster answer waits in their record

    // Own SRAM
    output logic                       mem_en,
    output logic                       mem_we,
    output logic [XLEN/8-1:0]         mem_be,
    output logic [MEM_DEPTH_LOG2-1:0] mem_addr,     // word address
    output logic [XLEN-1:0]           mem_wdata,
    input  logic [XLEN-1:0]           mem_rdata,

    // Cluster crossbar
    output logic                       xreq_valid,
    output mem_op_t                    xreq_op,
    output logic [XLEN-1:0]           xreq_addr,    // word address
    output logic [XLEN-1:0]           xreq_wdata,
    output logic [XLEN-1:0]           xreq_cmp,
    output logic [XLEN/8-1:0]         xreq_be,
    output logic [THREAD_IDX_W-1:0]   xreq_tag,
    input  logic                       xreq_ready,
    input  logic                       xresp_valid,
    input  logic [THREAD_IDX_W-1:0]   xresp_tag,
    input  logic [XLEN-1:0]           xresp_data
);

    // ---------------------------------------------------------------
    // LSU operation codes
    // ---------------------------------------------------------------
    localparam logic [3:0] LSU_OP_NONE       = 4'd0;
    localparam logic [3:0] LSU_OP_IFETCH     = 4'd1;  // instruction fetch (32-bit)
    localparam logic [3:0] LSU_OP_LOAD64     = 4'd2;  // 64-bit word load
    localparam logic [3:0] LSU_OP_STORE64    = 4'd3;  // 64-bit word store
    localparam logic [3:0] LSU_OP_LOAD32     = 4'd4;  // 32-bit load (for LI32)
    localparam logic [3:0] LSU_OP_LOAD_BYTE  = 4'd5;  // byte load (zero-extend)
    localparam logic [3:0] LSU_OP_STORE_BYTE = 4'd6;  // byte store
    localparam logic [3:0] LSU_OP_LOAD_HALF  = 4'd7;  // halfword load (zero-extend)
    localparam logic [3:0] LSU_OP_STORE_HALF = 4'd8;  // halfword store
    localparam logic [3:0] LSU_OP_LOAD_WORD  = 4'd9;  // 32-bit word load (zero-extend)
    localparam logic [3:0] LSU_OP_STORE_WORD = 4'd10; // 32-bit word store
    localparam logic [3:0] LSU_OP_CAS        = 4'd11; // CAS.TAGGED: one atomic request
    localparam logic [3:0] LSU_OP_FAA        = 4'd12; // FAA: one atomic request

    // ---------------------------------------------------------------
    // What an operation sends and what it gives back
    // ---------------------------------------------------------------
    function automatic logic is_store(logic [3:0] op);
        return op == LSU_OP_STORE64 || op == LSU_OP_STORE_BYTE ||
               op == LSU_OP_STORE_HALF || op == LSU_OP_STORE_WORD;
    endfunction

    function automatic mem_op_t mem_op(logic [3:0] op);
        if (op == LSU_OP_CAS) return MEM_CAS;
        if (op == LSU_OP_FAA) return MEM_FAA;
        if (is_store(op))     return MEM_WRITE;
        return MEM_READ;
    endfunction

    // The byte enables of a store, by the address's low bits
    function automatic logic [XLEN/8-1:0] store_be(logic [3:0] op, logic [2:0] low);
        case (op)
            LSU_OP_STORE_BYTE: return 8'h01 << low;
            LSU_OP_STORE_HALF: return 8'h03 << {low[2:1], 1'b0};
            LSU_OP_STORE_WORD: return low[2] ? 8'hF0 : 8'h0F;
            default:           return 8'hFF;
        endcase
    endfunction

    // A store's value in every lane of the word, so each lane its enables
    // select holds the right bytes
    function automatic logic [XLEN-1:0] store_lanes(logic [3:0] op, logic [XLEN-1:0] v);
        case (op)
            LSU_OP_STORE_BYTE: return {8{v[7:0]}};
            LSU_OP_STORE_HALF: return {4{v[15:0]}};
            LSU_OP_STORE_WORD: return {2{v[31:0]}};
            default:           return v;
        endcase
    endfunction

    // What a load gives from the word it read: its lanes, zero-extended;
    // a whole word for the rest, the atomics' old word included
    function automatic logic [XLEN-1:0] load_value(logic [3:0] op, logic [2:0] low,
                                                   logic [XLEN-1:0] w);
        case (op)
            LSU_OP_LOAD32, LSU_OP_LOAD_WORD:
                return low[2] ? {32'b0, w[63:32]} : {32'b0, w[31:0]};
            LSU_OP_LOAD_BYTE: return {56'b0, w[low*8 +: 8]};
            LSU_OP_LOAD_HALF: return {48'b0, w[{low[2:1], 1'b0}*8 +: 16]};
            default:          return w;
        endcase
    endfunction

    // Whether an access goes to the cluster: any address outside both the
    // low tile SRAM window [0, TILE_MEM_BYTES) and its Rev 0.2 private fast
    // alias [0x0001_0000_0000, 0x0001_0000_0000 + TILE_MEM_BYTES).
    localparam logic [XLEN-1:0] TILE_MEM_BYTES = XLEN'(1) << (MEM_DEPTH_LOG2 + 3);
    logic is_tile_low, is_tile_alias, is_cluster;
    assign is_tile_low   = (req_addr < TILE_MEM_BYTES);
    assign is_tile_alias = (req_addr >= ADDR_TILE_LOCAL_BASE) &&
                           (req_addr < (ADDR_TILE_LOCAL_BASE + TILE_MEM_BYTES));
    assign is_cluster    = !(is_tile_low || is_tile_alias);

    // ---------------------------------------------------------------
    // Own SRAM
    // ---------------------------------------------------------------
    typedef enum logic [1:0] {
        L_IDLE,
        L_READ,     // the word read is on mem_rdata; an atomic writes back
        L_STORE     // the store is written; answer it
    } lstate_t;

    lstate_t                   ls;
    logic [3:0]                l_op;
    logic [2:0]                l_low;
    logic [MEM_DEPTH_LOG2-1:0] l_addr;
    logic [XLEN-1:0]           l_data, l_cmp;

    logic local_take;
    assign local_take = req_valid && !is_cluster && (ls == L_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ls     <= L_IDLE;
            l_op   <= LSU_OP_NONE;
            l_low  <= '0;
            l_addr <= '0;
            l_data <= '0;
            l_cmp  <= '0;
        end else begin
            case (ls)
                L_IDLE: if (local_take) begin
                    ls     <= is_store(req_op) ? L_STORE : L_READ;
                    l_op   <= req_op;
                    l_low  <= req_addr[2:0];
                    l_addr <= req_addr[MEM_DEPTH_LOG2+2:3];
                    l_data <= req_wdata;
                    l_cmp  <= req_cmp;
                end
                default: ls <= L_IDLE;
            endcase
        end
    end

    // The local atomic's write-back, in its answering cycle
    logic l_atomic, l_writeback;
    assign l_atomic    = (l_op == LSU_OP_CAS) || (l_op == LSU_OP_FAA);
    assign l_writeback = (ls == L_READ) && l_atomic &&
                         atomic_stores(mem_op(l_op), mem_rdata, l_data, l_cmp);

    always_comb begin
        mem_en    = 1'b0;
        mem_we    = 1'b0;
        mem_be    = '0;
        mem_addr  = req_addr[MEM_DEPTH_LOG2+2:3];
        mem_wdata = '0;
        if (l_writeback) begin
            mem_en    = 1'b1;
            mem_we    = 1'b1;
            mem_be    = '1;
            mem_addr  = l_addr;
            mem_wdata = atomic_value(mem_op(l_op), mem_rdata, l_data);
        end else if (local_take) begin
            mem_en    = 1'b1;
            mem_we    = is_store(req_op);
            mem_be    = store_be(req_op, req_addr[2:0]);
            mem_wdata = store_lanes(req_op, req_wdata);
        end
    end

    // ---------------------------------------------------------------
    // Cluster: the request register and each thread's record
    // ---------------------------------------------------------------
    logic                    xr_valid;
    mem_op_t                 xr_op;
    logic [XLEN-1:0]         xr_addr, xr_wdata, xr_cmp;
    logic [XLEN/8-1:0]       xr_be;
    logic [THREAD_IDX_W-1:0] xr_tag;

    logic [NUM_THREADS-1:0]  rec_busy;   // the thread's access is in flight
    logic [NUM_THREADS-1:0]  rec_done;   // and its answer has come
    logic [XLEN-1:0]         rec_data [0:NUM_THREADS-1];
    logic [3:0]              rec_op   [0:NUM_THREADS-1];
    logic [2:0]              rec_low  [0:NUM_THREADS-1];

    logic cluster_take;
    assign cluster_take = req_valid && is_cluster && !xr_valid;

    assign xreq_valid = xr_valid;
    assign xreq_op    = xr_op;
    assign xreq_addr  = xr_addr;
    assign xreq_wdata = xr_wdata;
    assign xreq_cmp   = xr_cmp;
    assign xreq_be    = xr_be;
    assign xreq_tag   = xr_tag;

    // The running thread's answer: arriving now, or waiting in its record
    logic            arrives, c_valid;
    logic [XLEN-1:0] c_word;
    assign arrives = xresp_valid && (xresp_tag == thread);
    assign c_valid = rec_busy[thread] && (rec_done[thread] || arrives);
    assign c_word  = rec_done[thread] ? rec_data[thread] : xresp_data;

    assign remote   = rec_busy[thread];
    assign answered = rec_busy & rec_done;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xr_valid <= 1'b0;
            xr_op    <= MEM_READ;
            xr_addr  <= '0;
            xr_wdata <= '0;
            xr_cmp   <= '0;
            xr_be    <= '0;
            xr_tag   <= '0;
            rec_busy <= '0;
            rec_done <= '0;
            for (int t = 0; t < NUM_THREADS; t++) begin
                rec_data[t] <= '0;
                rec_op[t]   <= LSU_OP_NONE;
                rec_low[t]  <= '0;
            end
        end else begin
            if (cluster_take) begin
                xr_valid         <= 1'b1;
                xr_op            <= mem_op(req_op);
                xr_addr          <= {3'b0, req_addr[XLEN-1:3]};
                xr_wdata         <= store_lanes(req_op, req_wdata);
                xr_cmp           <= req_cmp;
                xr_be            <= store_be(req_op, req_addr[2:0]);
                xr_tag           <= thread;
                rec_busy[thread] <= 1'b1;
                rec_done[thread] <= 1'b0;
                rec_op[thread]   <= req_op;
                rec_low[thread]  <= req_addr[2:0];
            end else if (xr_valid && xreq_ready) begin
                xr_valid <= 1'b0;
            end
            if (xresp_valid) begin
                rec_done[xresp_tag] <= 1'b1;
                rec_data[xresp_tag] <= xresp_data;
            end
            // Taking the answer frees the record, after an arrival in the
            // same cycle
            if (resp_take && c_valid) begin
                rec_busy[thread] <= 1'b0;
                rec_done[thread] <= 1'b0;
            end
        end
    end

    // ---------------------------------------------------------------
    // To the control unit
    // ---------------------------------------------------------------
    always_comb begin
        req_ready  = is_cluster ? !xr_valid : (ls == L_IDLE);
        resp_valid = 1'b0;
        resp_rdata = '0;
        resp_inst  = '0;
        if (ls == L_READ) begin
            resp_valid = 1'b1;
            resp_rdata = load_value(l_op, l_low, mem_rdata);
            resp_inst  = l_low[2] ? mem_rdata[63:32] : mem_rdata[31:0];
        end else if (ls == L_STORE) begin
            resp_valid = 1'b1;
        end else if (c_valid) begin
            resp_valid = 1'b1;
            resp_rdata = load_value(rec_op[thread], rec_low[thread], c_word);
            resp_inst  = rec_low[thread][2] ? c_word[63:32] : c_word[31:0];
        end
    end

endmodule
