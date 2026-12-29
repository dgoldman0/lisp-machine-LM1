// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 GC Fixup (Pointer-Update) Engine (Revision 0.2)
//
// Walks an object region (or flat pointer list) and rewrites every traced ref
// pointing into [fwd_region_base, fwd_region_end) whose target carries a
// forwarding pointer:
//   - Forwarding header: is_header(hdr) && hdr[63:56] == 8'hFF
//   - Ref forwarding pointer: is_any_ref(hdr)
//
// Enforces all four Revision 0.2 movement-engine rules (spec/04-soc.md § 5.3,
// spec/05-memory-gc.md § 12.3):
//   - Rule 1: Never modifies object header mark bits.
//   - Rule 2: Walks 1-word and 2-word extended headers (HDR_EXTENDED = 5'd31,
//     payload base +16, 48-bit extended_size in Word 1) and skips raw payload
//     words of HDR_BYTEVEC, HDR_BIGNUM, HDR_DOUBLE, HDR_FOREIGN, HDR_CAP_DESC
//     words 1..3 (tracing ONLY word 0 target_ref), and HDR_RECORD count word
//     plus raw tail words (tracing ONLY payload words 1..t).
//   - Rule 3: Clears metadata bits [63:51] on every rewritten ref written into
//     [shared_base, shared_limit); preserves metadata bits [63:51] on private
//     heap writes.
//   - Rule 4: Holds busy high until the final write has received home
//     acknowledgement (mem_wr_ack, outstanding_writes == 0).
// ============================================================================
module lm1_gc_fixup
    import lm1_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,

    // Command interface
    input  logic               cmd_valid,
    output logic               cmd_ready,
    input  logic [XLEN-1:0]   cmd_region_base,  // region to fixup
    input  logic [XLEN-1:0]   cmd_region_size,  // size in bytes

    // Forwarding source region (latched from last copier command)
    input  logic [XLEN-1:0]   fwd_region_base,
    input  logic [XLEN-1:0]   fwd_region_end,

    // Shared-heap range (Rule 3: strip ref bits [63:51] on writes in range)
    input  logic [XLEN-1:0]   shared_base,
    input  logic [XLEN-1:0]   shared_limit,

    // Memory read port
    output logic               mem_rd_en,
    output logic [XLEN-1:0]   mem_rd_addr,
    input  logic               mem_rd_ready,
    input  logic [XLEN-1:0]   mem_rd_data,
    input  logic               mem_rd_valid,

    // Memory write port
    output logic               mem_wr_en,
    output logic [XLEN-1:0]   mem_wr_addr,
    output logic [XLEN-1:0]   mem_wr_data,
    input  logic               mem_wr_ready,
    input  logic               mem_wr_ack,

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
        CHECK_REF,
        READ_TARGET_HDR,
        WAIT_TARGET_HDR,
        WRITE_UPDATED,
        ADVANCE,
        DRAIN_ACKS
    } state_t;

    state_t                    st;
    logic [XLEN-1:0]          scan_addr;        // current word address
    logic [XLEN-1:0]          scan_end;         // region end address
    logic [XLEN-1:0]          obj_addr;         // base of current object
    logic [XLEN-1:0]          obj_end;          // address past current object
    logic [47:0]              obj_size;         // payload word count
    logic [47:0]              scan_limit;       // exclusive traced field limit
    logic [47:0]              field_idx;        // current field index inside object
    logic                      in_obj;           // 1 = walking object fields, 0 = flat slot
    logic [XLEN-1:0]          cur_word;         // latched slot word
    logic [XLEN-1:0]          write_word;       // computed updated ref to write

    // Rule 4: Home-acknowledged write counter
    logic [15:0]              outstanding_writes;
    logic                      wr_fire;
    logic                      acks_clear;

    assign busy      = (st != IDLE);
    assign cmd_ready = (st == IDLE);

    assign wr_fire    = mem_wr_en && mem_wr_ready;
    assign acks_clear = (outstanding_writes == 16'd0) ||
                        (outstanding_writes == 16'd1 && mem_wr_ack && !wr_fire);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            outstanding_writes <= 16'd0;
        end else begin
            case ({wr_fire, mem_wr_ack})
                2'b10:   outstanding_writes <= outstanding_writes + 16'd1;
                2'b01:   if (outstanding_writes != 16'd0)
                             outstanding_writes <= outstanding_writes - 16'd1;
                default: ;
            endcase
        end
    end

    // Extract destination address from either 0xFF forwarding header or ref fwd ptr
    function automatic logic [XLEN-1:0] extract_fwd_addr(logic [XLEN-1:0] fwd);
        if (is_fwd_header(fwd))
            return {8'b0, fwd[55:3], 3'b0};
        else
            return ref_address(fwd);
    endfunction

    // Update ref preserving metadata [63:51] in private heap, stripping in shared heap
    function automatic logic [XLEN-1:0] build_updated_ref(
        logic [XLEN-1:0] old_ref,
        logic [XLEN-1:0] fwd,
        logic [XLEN-1:0] dst_slot_addr,
        logic [XLEN-1:0] s_base,
        logic [XLEN-1:0] s_limit
    );
        logic [XLEN-1:0] new_addr;
        logic [XLEN-1:0] updated;
        new_addr = extract_fwd_addr(fwd);
        updated  = {old_ref[63:51], new_addr[50:3], old_ref[2:0]};
        if ((dst_slot_addr >= s_base) && (dst_slot_addr < s_limit))
            return updated & REF_SHARED_MASK;
        else
            return updated;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st         <= IDLE;
            scan_addr  <= '0;
            scan_end   <= '0;
            obj_addr   <= '0;
            obj_end    <= '0;
            obj_size   <= '0;
            scan_limit <= '0;
            field_idx  <= '0;
            in_obj     <= 1'b0;
            cur_word   <= '0;
            write_word <= '0;
        end else begin
            case (st)
            IDLE: begin
                if (cmd_valid) begin
                    scan_addr <= cmd_region_base;
                    scan_end  <= cmd_region_base + cmd_region_size;
                    in_obj    <= 1'b0;
                    st        <= READ_HDR;
                end
            end

            READ_HDR: begin
                if (scan_addr >= scan_end) begin
                    st <= DRAIN_ACKS;
                end else if (mem_rd_ready) begin
                    st <= WAIT_HDR;
                end
            end

            WAIT_HDR: begin
                if (mem_rd_valid) begin
                    if (is_header(mem_rd_data) && !is_fwd_header(mem_rd_data)) begin
                        obj_addr <= scan_addr;
                        if (header_subtype(mem_rd_data) == HDR_EXTENDED) begin
                            scan_addr <= scan_addr + 64'd8;
                            st        <= READ_EXT_HDR;
                        end else begin
                            automatic logic [4:0]      sub;
                            automatic logic [47:0]     p_words;
                            automatic logic [XLEN-1:0] p_base;
                            automatic logic [XLEN-1:0] o_next;
                            sub      = header_subtype(mem_rd_data);
                            p_words  = {32'd0, header_size(mem_rd_data)};
                            p_base   = scan_addr + 64'd8;
                            o_next   = p_base + {13'd0, p_words, 3'b000};
                            obj_size <= p_words;
                            obj_end  <= o_next;

                            if (p_words == 48'd0 || hdr_is_all_raw(sub)) begin
                                scan_addr <= o_next;
                                in_obj    <= 1'b0;
                                st        <= READ_HDR;
                            end else if (sub == HDR_CAP_DESC) begin
                                scan_limit <= 48'd1;
                                field_idx  <= 48'd0;
                                scan_addr  <= p_base;
                                in_obj     <= 1'b1;
                                st         <= READ_FIELD;
                            end else if (sub == HDR_RECORD) begin
                                scan_addr  <= p_base;
                                in_obj     <= 1'b1;
                                st         <= READ_REC_CNT;
                            end else begin
                                scan_limit <= p_words;
                                field_idx  <= 48'd0;
                                scan_addr  <= p_base;
                                in_obj     <= 1'b1;
                                st         <= READ_FIELD;
                            end
                        end
                    end else if (is_any_ref(mem_rd_data)) begin
                        // Flat pointer list / root slot
                        cur_word <= mem_rd_data;
                        in_obj   <= 1'b0;
                        st       <= CHECK_REF;
                    end else begin
                        scan_addr <= scan_addr + 64'd8;
                        in_obj    <= 1'b0;
                        st        <= READ_HDR;
                    end
                end
            end

            READ_EXT_HDR: begin
                if (scan_addr >= scan_end) begin
                    st <= DRAIN_ACKS;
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
                        scan_addr <= o_next;
                        in_obj    <= 1'b0;
                        st        <= READ_HDR;
                    end else if (sub == HDR_CAP_DESC) begin
                        scan_limit <= 48'd1;
                        field_idx  <= 48'd0;
                        scan_addr  <= p_base;
                        in_obj     <= 1'b1;
                        st         <= READ_FIELD;
                    end else if (sub == HDR_RECORD) begin
                        scan_addr  <= p_base;
                        in_obj     <= 1'b1;
                        st         <= READ_REC_CNT;
                    end else begin
                        scan_limit <= p_words;
                        field_idx  <= 48'd0;
                        scan_addr  <= p_base;
                        in_obj     <= 1'b1;
                        st         <= READ_FIELD;
                    end
                end
            end

            READ_REC_CNT: begin
                if (scan_addr >= scan_end) begin
                    st <= DRAIN_ACKS;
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
                        scan_limit <= 48'd1 + t_clamped;
                        field_idx  <= 48'd1;
                        scan_addr  <= scan_addr + 64'd8;
                        st         <= READ_FIELD;
                    end else begin
                        scan_addr  <= obj_end;
                        in_obj     <= 1'b0;
                        st         <= READ_HDR;
                    end
                end
            end

            READ_FIELD: begin
                if (field_idx >= scan_limit || scan_addr >= scan_end) begin
                    scan_addr <= obj_end;
                    in_obj    <= 1'b0;
                    st        <= READ_HDR;
                end else if (mem_rd_ready) begin
                    st <= WAIT_FIELD;
                end
            end

            WAIT_FIELD: begin
                if (mem_rd_valid) begin
                    cur_word <= mem_rd_data;
                    st       <= CHECK_REF;
                end
            end

            CHECK_REF: begin
                if (is_any_ref(cur_word)) begin
                    automatic logic [XLEN-1:0] ref_addr;
                    ref_addr = ref_address(cur_word);
                    if (ref_addr >= fwd_region_base && ref_addr < fwd_region_end)
                        st <= READ_TARGET_HDR;
                    else
                        st <= ADVANCE;
                end else begin
                    st <= ADVANCE;
                end
            end

            READ_TARGET_HDR: begin
                if (mem_rd_ready)
                    st <= WAIT_TARGET_HDR;
            end

            WAIT_TARGET_HDR: begin
                if (mem_rd_valid) begin
                    if (is_fwd_header(mem_rd_data) || is_any_ref(mem_rd_data)) begin
                        write_word <= build_updated_ref(
                            cur_word, mem_rd_data, scan_addr,
                            shared_base, shared_limit
                        );
                        st <= WRITE_UPDATED;
                    end else begin
                        st <= ADVANCE;
                    end
                end
            end

            WRITE_UPDATED: begin
                if (mem_wr_ready)
                    st <= ADVANCE;
            end

            ADVANCE: begin
                scan_addr <= scan_addr + 64'd8;
                if (in_obj) begin
                    field_idx <= field_idx + 48'd1;
                    st        <= READ_FIELD;
                end else begin
                    st        <= READ_HDR;
                end
            end

            // Rule 4: Do not clear busy until final write ack arrives
            DRAIN_ACKS: begin
                if (acks_clear)
                    st <= IDLE;
            end

            default: st <= IDLE;
            endcase
        end
    end

    // Memory read port
    assign mem_rd_en   = ((st == READ_HDR     ||
                           st == READ_EXT_HDR ||
                           st == READ_REC_CNT) && (scan_addr < scan_end)) ||
                         ((st == READ_FIELD) && (field_idx < scan_limit) &&
                          (scan_addr < scan_end)) ||
                         (st == READ_TARGET_HDR);
    assign mem_rd_addr = (st == READ_TARGET_HDR) ? ref_address(cur_word)
                                                 : scan_addr;

    // Memory write port
    assign mem_wr_en   = (st == WRITE_UPDATED);
    assign mem_wr_addr = scan_addr;
    assign mem_wr_data = write_word;

endmodule
