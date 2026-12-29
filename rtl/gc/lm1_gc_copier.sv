// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 GC Copier Engine (Revision 0.2)
//
// Copies live objects from a source region to a destination region in up to
// 64-byte (8-word) aligned write bursts, enforcing all four Revision 0.2
// movement-engine rules (spec/04-soc.md § 5.3, spec/05-memory-gc.md § 12.3):
//   - Rule 1: Leaves shared-heap mark bits outside object headers.
//   - Rule 2: Handles 1-word headers and 2-word extended headers
//     (HDR_EXTENDED = 5'd31, 48-bit extended_size in Word 1). Copies BOTH
//     Word 0 and Word 1 + full payload, then writes the 0xFF forwarding
//     pointer ONLY to source Word 0, preserving source Word 1 intact.
//     Raw payload words (HDR_BYTEVEC, HDR_BIGNUM, HDR_DOUBLE, HDR_FOREIGN,
//     HDR_CAP_DESC words 1..3, HDR_RECORD count and raw tail) are copied
//     verbatim without metadata modification.
//   - Rule 3: Whenever writing a traced reference (is_any_ref) into an
//     address inside [shared_base, shared_limit), clears metadata bits
//     [63:51] (w & 64'h0007_FFFF_FFFF_FFFF).
//   - Rule 4: Enforces copy-then-flip (drains destination write acks before
//     installing source Word 0's forwarding pointer) and NEVER clears busy
//     until the final write transaction has received home acknowledgement
//     (mem_wr_ack, outstanding_writes == 0).
// ============================================================================
module lm1_gc_copier
    import lm1_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,

    // Command interface
    input  logic               cmd_valid,
    output logic               cmd_ready,
    input  logic [XLEN-1:0]   cmd_src_base,    // source region start
    input  logic [XLEN-1:0]   cmd_dst_base,    // destination region start
    input  logic [XLEN-1:0]   cmd_size,        // source region size in bytes

    // Shared-heap range (Rule 3: strip ref bits [63:51] on writes in range)
    input  logic [XLEN-1:0]   shared_base,
    input  logic [XLEN-1:0]   shared_limit,

    // Memory read port
    output logic               mem_rd_en,
    output logic [XLEN-1:0]   mem_rd_addr,
    input  logic               mem_rd_ready,
    input  logic [XLEN-1:0]   mem_rd_data,
    input  logic               mem_rd_valid,

    // Memory write port (supports 64-byte / 8-word burst framing)
    output logic               mem_wr_en,
    output logic [XLEN-1:0]   mem_wr_addr,
    output logic [XLEN-1:0]   mem_wr_data,
    output logic [3:0]         mem_wr_burst_len,   // 1..8 words in this burst
    output logic [2:0]         mem_wr_burst_beat,  // 0..burst_len-1
    output logic               mem_wr_burst_last,  // 1 on final beat of burst
    input  logic               mem_wr_ready,
    input  logic               mem_wr_ack,         // 1 ack per completed burst/write

    // Status
    output logic               busy,
    output logic [XLEN-1:0]   dst_ptr          // current dst allocation pointer
);

    typedef enum logic [3:0] {
        IDLE,
        READ_HDR,
        WAIT_HDR,
        READ_EXT_HDR,
        WAIT_EXT_HDR,
        PREP_CHUNK,
        FILL_CHUNK,
        WAIT_RD_CHUNK,
        WRITE_BURST,
        WAIT_OBJ_ACKS,
        INSTALL_FWD,
        WAIT_FWD_ACK,
        DRAIN_ACKS
    } copy_state_t;

    copy_state_t             st;
    logic [XLEN-1:0]        src_end;
    logic [XLEN-1:0]        src_addr;          // current source read pointer
    logic [XLEN-1:0]        dst_addr;          // current dest write pointer
    logic [XLEN-1:0]        obj_src;           // source object Word 0 address
    logic [XLEN-1:0]        obj_dst;           // dest object Word 0 address
    logic [XLEN-1:0]        hdr0_val;          // latched Word 0 header
    logic [XLEN-1:0]        hdr1_val;          // latched Word 1 extended header
    logic                    is_ext;            // 1 = 2-word extended header
    logic [4:0]              actual_sub;        // effective header subtype
    logic [47:0]            obj_size;          // payload words
    logic [47:0]            total_words;       // header words + payload words
    logic [47:0]            raw_idx;           // current logical word index in object
    logic [47:0]            rec_tagged_cnt;    // HDR_RECORD tagged field count t

    // 64-byte (8-word) burst buffer
    logic [XLEN-1:0]        burst_buf [0:7];
    logic [XLEN-1:0]        chunk_dst_base;
    logic [3:0]              chunk_len;         // 1..8
    logic [3:0]              fill_idx;          // 0..chunk_len
    logic [3:0]              beat_idx;          // 0..chunk_len-1

    // Rule 4: Home-acknowledged write tracking (1 ack per completed burst)
    logic [15:0]            outstanding_writes;
    logic                    wr_txn_fire;
    logic                    acks_clear;

    assign busy      = (st != IDLE);
    assign cmd_ready = (st == IDLE);
    assign dst_ptr   = dst_addr;

    // Forwarding pointer: gc_bits=0xFF, new address in [55:3], TAG_HEADER
    function automatic logic [XLEN-1:0] make_fwd_ptr(logic [XLEN-1:0] new_addr);
        return {8'hFF, new_addr[55:3], TAG_HEADER};
    endfunction

    assign wr_txn_fire = mem_wr_en && mem_wr_ready && mem_wr_burst_last;
    assign acks_clear  = (outstanding_writes == 16'd0) ||
                         (outstanding_writes == 16'd1 && mem_wr_ack && !wr_txn_fire);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            outstanding_writes <= 16'd0;
        end else begin
            case ({wr_txn_fire, mem_wr_ack})
                2'b10:   outstanding_writes <= outstanding_writes + 16'd1;
                2'b01:   if (outstanding_writes != 16'd0)
                             outstanding_writes <= outstanding_writes - 16'd1;
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st             <= IDLE;
            src_end        <= '0;
            src_addr       <= '0;
            dst_addr       <= '0;
            obj_src        <= '0;
            obj_dst        <= '0;
            hdr0_val       <= '0;
            hdr1_val       <= '0;
            is_ext         <= 1'b0;
            actual_sub     <= '0;
            obj_size       <= '0;
            total_words    <= '0;
            raw_idx        <= '0;
            rec_tagged_cnt <= '0;
            chunk_dst_base <= '0;
            chunk_len      <= 4'd1;
            fill_idx       <= '0;
            beat_idx       <= '0;
            for (int i = 0; i < 8; i++)
                burst_buf[i] <= '0;
        end else begin
            case (st)
            IDLE: begin
                if (cmd_valid) begin
                    src_addr <= cmd_src_base;
                    dst_addr <= cmd_dst_base;
                    src_end  <= cmd_src_base + cmd_size;
                    st       <= READ_HDR;
                end
            end

            READ_HDR: begin
                if (src_addr >= src_end) begin
                    st <= DRAIN_ACKS;
                end else if (mem_rd_ready) begin
                    st <= WAIT_HDR;
                end
            end

            WAIT_HDR: begin
                if (mem_rd_valid) begin
                    if (is_header(mem_rd_data) && !is_fwd_header(mem_rd_data)) begin
                        obj_src        <= src_addr;
                        obj_dst        <= dst_addr;
                        hdr0_val       <= mem_rd_data;
                        raw_idx        <= 48'd0;
                        rec_tagged_cnt <= 48'd0;
                        if (header_subtype(mem_rd_data) == HDR_EXTENDED) begin
                            is_ext   <= 1'b1;
                            src_addr <= src_addr + 64'd8;
                            st       <= READ_EXT_HDR;
                        end else begin
                            automatic logic [47:0] p_words;
                            p_words     = {32'd0, header_size(mem_rd_data)};
                            is_ext      <= 1'b0;
                            actual_sub  <= header_subtype(mem_rd_data);
                            obj_size    <= p_words;
                            total_words <= 48'd1 + p_words;
                            src_addr    <= src_addr + 64'd8;
                            st          <= PREP_CHUNK;
                        end
                    end else begin
                        // Already forwarded or not a header: advance 1 word
                        src_addr <= src_addr + 64'd8;
                        st       <= READ_HDR;
                    end
                end
            end

            READ_EXT_HDR: begin
                if (mem_rd_ready)
                    st <= WAIT_EXT_HDR;
            end

            WAIT_EXT_HDR: begin
                if (mem_rd_valid) begin
                    automatic logic [47:0] p_words;
                    p_words     = mem_rd_data[63:16];
                    hdr1_val    <= mem_rd_data;
                    actual_sub  <= header_subtype(mem_rd_data);
                    obj_size    <= p_words;
                    total_words <= 48'd2 + p_words;
                    src_addr    <= src_addr + 64'd8;   // now obj_src + 16
                    st          <= PREP_CHUNK;
                end
            end

            PREP_CHUNK: begin
                if (raw_idx >= total_words) begin
                    // All object words written; await destination acks before flip
                    st <= WAIT_OBJ_ACKS;
                end else begin
                    automatic logic [47:0] rem;
                    automatic logic [3:0]  line_room;
                    rem            = total_words - raw_idx;
                    line_room      = 4'd8 - {1'b0, dst_addr[5:3]};
                    chunk_len      <= (rem >= {44'd0, line_room}) ? line_room : rem[3:0];
                    chunk_dst_base <= dst_addr;
                    fill_idx       <= 4'd0;
                    st             <= FILL_CHUNK;
                end
            end

            FILL_CHUNK: begin
                if (fill_idx >= chunk_len) begin
                    beat_idx <= 4'd0;
                    st       <= WRITE_BURST;
                end else if (raw_idx == 48'd0) begin
                    burst_buf[fill_idx[2:0]] <= hdr0_val;
                    fill_idx                 <= fill_idx + 4'd1;
                    raw_idx                  <= raw_idx + 48'd1;
                end else if (is_ext && (raw_idx == 48'd1)) begin
                    burst_buf[fill_idx[2:0]] <= hdr1_val;
                    fill_idx                 <= fill_idx + 4'd1;
                    raw_idx                  <= raw_idx + 48'd1;
                end else if (mem_rd_ready) begin
                    st <= WAIT_RD_CHUNK;
                end
            end

            WAIT_RD_CHUNK: begin
                if (mem_rd_valid) begin
                    automatic logic [47:0]     p_idx;
                    automatic logic [47:0]     eff_rec_cnt;
                    automatic logic            w_traced;
                    automatic logic [XLEN-1:0] w_dst;
                    automatic logic [XLEN-1:0] w_out;

                    p_idx       = raw_idx - (is_ext ? 48'd2 : 48'd1);
                    eff_rec_cnt = rec_tagged_cnt;

                    if (actual_sub == HDR_RECORD && p_idx == 48'd0) begin
                        automatic logic signed [XLEN-1:0] t_s;
                        automatic logic [47:0]            max_t;
                        t_s   = untag_fixnum(mem_rd_data);
                        max_t = (obj_size > 48'd1) ? (obj_size - 48'd1) : 48'd0;
                        if (is_fixnum(mem_rd_data) && (t_s > 64'sd0) && (max_t != 48'd0))
                            eff_rec_cnt = (t_s[62:0] >= {15'd0, max_t}) ? max_t : t_s[47:0];
                        else
                            eff_rec_cnt = 48'd0;
                        rec_tagged_cnt <= eff_rec_cnt;
                    end

                    // Rule 2: identify whether payload word p_idx is traced or raw
                    if (hdr_is_all_raw(actual_sub))
                        w_traced = 1'b0;
                    else if (actual_sub == HDR_CAP_DESC)
                        w_traced = (p_idx == 48'd0);
                    else if (actual_sub == HDR_RECORD)
                        w_traced = (p_idx >= 48'd1) && (p_idx <= eff_rec_cnt);
                    else
                        w_traced = 1'b1;

                    // Rule 3: clear ref metadata bits [63:51] on shared-heap writes
                    w_dst = chunk_dst_base + {57'd0, fill_idx, 3'b000};
                    if (w_traced && is_any_ref(mem_rd_data) &&
                        (w_dst >= shared_base) && (w_dst < shared_limit))
                        w_out = mem_rd_data & REF_SHARED_MASK;
                    else
                        w_out = mem_rd_data;

                    burst_buf[fill_idx[2:0]] <= w_out;
                    src_addr                 <= src_addr + 64'd8;
                    fill_idx                 <= fill_idx + 4'd1;
                    raw_idx                  <= raw_idx + 48'd1;
                    st                       <= FILL_CHUNK;
                end
            end

            WRITE_BURST: begin
                if (mem_wr_ready) begin
                    if (beat_idx == (chunk_len - 4'd1)) begin
                        dst_addr <= chunk_dst_base + {57'd0, chunk_len, 3'b000};
                        st       <= PREP_CHUNK;
                    end else begin
                        beat_idx <= beat_idx + 4'd1;
                    end
                end
            end

            // Copy-then-flip barrier: await all destination write acks before
            // overwriting source Word 0 with the forwarding pointer.
            WAIT_OBJ_ACKS: begin
                if (acks_clear)
                    st <= INSTALL_FWD;
            end

            // Install 0xFF forwarding pointer ONLY at source Word 0 (preserving
            // source Word 1 intact for 2-word extended objects).
            INSTALL_FWD: begin
                if (mem_wr_ready)
                    st <= WAIT_FWD_ACK;
            end

            WAIT_FWD_ACK: begin
                if (acks_clear)
                    st <= READ_HDR;
            end

            // Rule 4: Do not clear busy until final home write ack arrives
            DRAIN_ACKS: begin
                if (acks_clear)
                    st <= IDLE;
            end

            default: st <= IDLE;
            endcase
        end
    end

    // Memory read control
    wire fill_needs_read = (st == FILL_CHUNK) &&
                           (fill_idx < chunk_len) &&
                           !(raw_idx == 48'd0) &&
                           !(is_ext && (raw_idx == 48'd1));

    assign mem_rd_en   = ((st == READ_HDR) && (src_addr < src_end)) ||
                         (st == READ_EXT_HDR) ||
                         fill_needs_read;
    assign mem_rd_addr = src_addr;

    // Memory write control
    assign mem_wr_en         = (st == WRITE_BURST) || (st == INSTALL_FWD);
    assign mem_wr_addr       = (st == INSTALL_FWD)
                             ? obj_src
                             : (chunk_dst_base + {57'd0, beat_idx, 3'b000});
    assign mem_wr_data       = (st == INSTALL_FWD)
                             ? make_fwd_ptr(obj_dst)
                             : burst_buf[beat_idx[2:0]];
    assign mem_wr_burst_len  = (st == INSTALL_FWD) ? 4'd1 : chunk_len;
    assign mem_wr_burst_beat = (st == INSTALL_FWD) ? 3'd0 : beat_idx[2:0];
    assign mem_wr_burst_last = (st == INSTALL_FWD)
                             ? 1'b1
                             : (beat_idx == (chunk_len - 4'd1));

endmodule
