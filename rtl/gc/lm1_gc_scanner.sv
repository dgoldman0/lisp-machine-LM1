// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 GC Scanner Engine (Revision 0.2)
//
// Walks a memory region (base..base+size) object-by-object, enforcing the
// Revision 0.2 movement-engine rules (spec/04-soc.md § 5.3,
// spec/05-memory-gc.md § 12.3):
//   - Rule 1: Read-only scan; never writes mark bits into object headers.
//   - Rule 2: Handles 1-word headers and 2-word extended headers
//     (HDR_EXTENDED = 5'd31, payload base +16, 48-bit extended_size in Word 1)
//     and skips raw payload words by effective header subtype:
//       * HDR_BYTEVEC (3), HDR_BIGNUM (6), HDR_DOUBLE (8), HDR_FOREIGN (14):
//         skip ALL payload words.
//       * HDR_CAP_DESC (17): trace ONLY payload word 0 (target_ref), skip
//         raw words 1..size-1.
//       * HDR_RECORD (16): read payload word 0 (fixnum tagged count t),
//         trace ONLY payload words 1..t, skip count word and raw tail words.
//
// Interface:
//   - cmd_valid/cmd_ready: accept a scan command (base + size)
//   - mem port: issues reads (with mem_rd_ready backpressure for NoC)
//   - result port: streams discovered (obj_addr, field_idx, ref) tuples
//   - busy: asserted while scanning
// ============================================================================
module lm1_gc_scanner
    import lm1_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,

    // Command interface
    input  logic               cmd_valid,
    output logic               cmd_ready,
    input  logic [XLEN-1:0]   cmd_base,        // region start address
    input  logic [XLEN-1:0]   cmd_size,        // region size in bytes

    // Memory read port
    output logic               mem_rd_en,
    output logic [XLEN-1:0]   mem_rd_addr,
    input  logic               mem_rd_ready,
    input  logic [XLEN-1:0]   mem_rd_data,
    input  logic               mem_rd_valid,

    // Result output: discovered refs
    output logic               res_valid,
    output logic [XLEN-1:0]   res_obj_addr,    // container object address
    output logic [15:0]        res_field,       // payload field index
    output logic [XLEN-1:0]   res_ref,         // the ref value
    input  logic               res_ready,       // consumer can accept

    // Status
    output logic               busy
);

    typedef enum logic [3:0] {
        IDLE,
        READ_HDR,
        WAIT_HDR,
        READ_EXT_HDR,
        WAIT_EXT_HDR,
        READ_REC_CNT,
        WAIT_REC_CNT,
        READ_FIELD,
        WAIT_FIELD,
        EMIT_REF,
        DONE
    } scan_state_t;

    scan_state_t             st;
    logic [XLEN-1:0]        region_end;
    logic [XLEN-1:0]        cur_addr;          // current word address
    logic [XLEN-1:0]        obj_addr;          // base of current object
    logic [XLEN-1:0]        obj_end;           // address immediately past current object
    logic [47:0]            obj_size;          // payload word count (up to 48 bits)
    logic [47:0]            scan_limit;        // exclusive upper payload word index to trace
    logic [47:0]            field_idx;         // current payload word index
    logic [XLEN-1:0]        scan_data;         // latched field value

    assign busy      = (st != IDLE);
    assign cmd_ready = (st == IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st         <= IDLE;
            region_end <= '0;
            cur_addr   <= '0;
            obj_addr   <= '0;
            obj_end    <= '0;
            obj_size   <= '0;
            scan_limit <= '0;
            field_idx  <= '0;
            scan_data  <= '0;
        end else begin
            case (st)
            IDLE: begin
                if (cmd_valid) begin
                    cur_addr   <= cmd_base;
                    region_end <= cmd_base + cmd_size;
                    st         <= READ_HDR;
                end
            end

            READ_HDR: begin
                if (cur_addr >= region_end) begin
                    st <= DONE;
                end else if (mem_rd_ready) begin
                    st <= WAIT_HDR;
                end
            end

            WAIT_HDR: begin
                if (mem_rd_valid) begin
                    if (is_header(mem_rd_data) && !is_fwd_header(mem_rd_data)) begin
                        obj_addr <= cur_addr;
                        if (header_subtype(mem_rd_data) == HDR_EXTENDED) begin
                            // 2-word extended header: read Word 1 at +8
                            cur_addr <= cur_addr + 64'd8;
                            st       <= READ_EXT_HDR;
                        end else begin
                            automatic logic [4:0]      sub;
                            automatic logic [47:0]     p_words;
                            automatic logic [XLEN-1:0] p_base;
                            automatic logic [XLEN-1:0] o_next;
                            sub     = header_subtype(mem_rd_data);
                            p_words = {32'd0, header_size(mem_rd_data)};
                            p_base  = cur_addr + 64'd8;
                            o_next  = p_base + {13'd0, p_words, 3'b000};
                            obj_size <= p_words;
                            obj_end  <= o_next;

                            if (p_words == 48'd0 || hdr_is_all_raw(sub)) begin
                                // Empty or all-raw payload: skip entire object
                                cur_addr <= o_next;
                                st       <= READ_HDR;
                            end else if (sub == HDR_CAP_DESC) begin
                                // Trace ONLY payload word 0 (target_ref), skip words 1..3
                                scan_limit <= 48'd1;
                                field_idx  <= 48'd0;
                                cur_addr   <= p_base;
                                st         <= READ_FIELD;
                            end else if (sub == HDR_RECORD) begin
                                // Read payload word 0 (fixnum count t)
                                cur_addr   <= p_base;
                                st         <= READ_REC_CNT;
                            end else begin
                                scan_limit <= p_words;
                                field_idx  <= 48'd0;
                                cur_addr   <= p_base;
                                st         <= READ_FIELD;
                            end
                        end
                    end else begin
                        // Not a live header (or forwarding pointer): advance 1 word
                        cur_addr <= cur_addr + 64'd8;
                        st       <= READ_HDR;
                    end
                end
            end

            READ_EXT_HDR: begin
                if (cur_addr >= region_end) begin
                    st <= DONE;
                end else if (mem_rd_ready) begin
                    st <= WAIT_EXT_HDR;
                end
            end

            WAIT_EXT_HDR: begin
                if (mem_rd_valid) begin
                    automatic logic [4:0]      sub;
                    automatic logic [47:0]     p_words;
                    automatic logic [XLEN-1:0] p_base;
                    automatic logic [XLEN-1:0] o_next;
                    sub      = header_subtype(mem_rd_data);
                    p_words  = mem_rd_data[63:16];
                    p_base   = obj_addr + 64'd16;
                    o_next   = p_base + {13'd0, p_words, 3'b000};
                    obj_size <= p_words;
                    obj_end  <= o_next;

                    if (p_words == 48'd0 || hdr_is_all_raw(sub)) begin
                        cur_addr <= o_next;
                        st       <= READ_HDR;
                    end else if (sub == HDR_CAP_DESC) begin
                        scan_limit <= 48'd1;
                        field_idx  <= 48'd0;
                        cur_addr   <= p_base;
                        st         <= READ_FIELD;
                    end else if (sub == HDR_RECORD) begin
                        cur_addr   <= p_base;
                        st         <= READ_REC_CNT;
                    end else begin
                        scan_limit <= p_words;
                        field_idx  <= 48'd0;
                        cur_addr   <= p_base;
                        st         <= READ_FIELD;
                    end
                end
            end

            READ_REC_CNT: begin
                if (cur_addr >= region_end) begin
                    st <= DONE;
                end else if (mem_rd_ready) begin
                    st <= WAIT_REC_CNT;
                end
            end

            WAIT_REC_CNT: begin
                if (mem_rd_valid) begin
                    automatic logic signed [XLEN-1:0] t_s;
                    automatic logic [47:0]            max_t;
                    automatic logic [47:0]            t_clamped;
                    t_s   = untag_fixnum(mem_rd_data);
                    max_t = (obj_size > 48'd1) ? (obj_size - 48'd1) : 48'd0;
                    if (is_fixnum(mem_rd_data) && (t_s > 64'sd0) && (max_t != 48'd0)) begin
                        t_clamped  = (t_s[62:0] >= {15'd0, max_t}) ? max_t : t_s[47:0];
                        // Payload word 0 is count (skipped); trace payload words 1..t_clamped
                        scan_limit <= 48'd1 + t_clamped;
                        field_idx  <= 48'd1;
                        cur_addr   <= cur_addr + 64'd8;
                        st         <= READ_FIELD;
                    end else begin
                        // Zero tagged fields: skip entire record
                        cur_addr   <= obj_end;
                        st         <= READ_HDR;
                    end
                end
            end

            READ_FIELD: begin
                if (field_idx >= scan_limit || cur_addr >= region_end) begin
                    // All traced fields scanned: jump past any raw tail words
                    cur_addr <= obj_end;
                    st       <= READ_HDR;
                end else if (mem_rd_ready) begin
                    st <= WAIT_FIELD;
                end
            end

            WAIT_FIELD: begin
                if (mem_rd_valid) begin
                    scan_data <= mem_rd_data;
                    if (is_any_ref(mem_rd_data)) begin
                        st <= EMIT_REF;
                    end else begin
                        field_idx <= field_idx + 48'd1;
                        cur_addr  <= cur_addr + 64'd8;
                        st        <= READ_FIELD;
                    end
                end
            end

            EMIT_REF: begin
                if (res_ready) begin
                    field_idx <= field_idx + 48'd1;
                    cur_addr  <= cur_addr + 64'd8;
                    st        <= READ_FIELD;
                end
            end

            DONE: begin
                st <= IDLE;
            end

            default: st <= IDLE;
            endcase
        end
    end

    // Memory read control
    assign mem_rd_en   = ((st == READ_HDR     ||
                           st == READ_EXT_HDR ||
                           st == READ_REC_CNT) && (cur_addr < region_end)) ||
                         ((st == READ_FIELD) && (field_idx < scan_limit) &&
                          (cur_addr < region_end));
    assign mem_rd_addr = cur_addr;

    // Result output
    assign res_valid    = (st == EMIT_REF);
    assign res_obj_addr = obj_addr;
    assign res_field    = field_idx[15:0];
    assign res_ref      = scan_data;

endmodule
