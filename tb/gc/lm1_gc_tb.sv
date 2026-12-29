// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Revision 0.2 GC Movement Engine Verilator Testbench
//
// Directly verifies lm1_gc_engine_top (scanner, copier, fixup) against all
// four mandatory Revision 0.2 movement-engine rules (spec/04-soc.md § 5.3,
// spec/05-memory-gc.md § 12.3):
//   1. Scanner: 2-word HDR_EXTENDED (+16 payload base), skipping raw words of
//      HDR_BYTEVEC, HDR_BIGNUM, HDR_DOUBLE, HDR_FOREIGN, HDR_CAP_DESC (trace
//      word 0 only), and HDR_RECORD (trace words 1..t only).
//   2. Copier: 2-word HDR_EXTENDED copy preserving source Word 1 intact while
//      overwriting source Word 0 with 0xFF forwarding header, 64-byte (8-beat)
//      aligned write burst framing, Rule 3 clearing bits [63:51] on traced
//      refs written into [shared_base, shared_limit) while preserving raw
//      words and preserving [63:51] on private-heap copies.
//   3. Fixup: recognizing both 0xFF forwarding headers and ref forwarding
//      pointers, 2-word HDR_EXTENDED +16 payload base, skipping raw words of
//      HDR_RECORD / HDR_CAP_DESC / HDR_BYTEVEC, and Rule 3 clearing [63:51]
//      on shared-heap writes while preserving [63:51] on private-heap writes.
//   4. Home-acknowledged completion (Rule 4): multi-cycle mem_wr_ack delay
//      with copy-then-flip ordering verification and busy held high until
//      final home write acknowledgement arrives.
// ============================================================================
module lm1_gc_tb;
    import lm1_pkg::*;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic rst_n = 1'b0;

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
    // DUT signals
    // ---------------------------------------------------------------
    logic               cmd_valid = 1'b0;
    logic [3:0]         cmd_op    = 4'd0;
    logic [XLEN-1:0]   cmd_arg0  = '0;
    logic [XLEN-1:0]   cmd_arg1  = '0;
    logic [XLEN-1:0]   cmd_arg2  = '0;
    logic               cmd_ready;
    logic               busy;

    logic [XLEN-1:0]   shared_base  = ADDR_SHARED_BASE;   // 0x0000_0000_0000
    logic [XLEN-1:0]   shared_limit = ADDR_SHARED_LIMIT;  // 0x0001_0000_0000

    logic               cfg_fwd_override = 1'b0;
    logic [XLEN-1:0]   cfg_fwd_base     = '0;
    logic [XLEN-1:0]   cfg_fwd_end      = '0;

    logic               mem_rd_en;
    logic [XLEN-1:0]   mem_rd_addr;
    logic               mem_rd_ready = 1'b1;
    logic [XLEN-1:0]   mem_rd_data  = '0;
    logic               mem_rd_valid = 1'b0;

    logic               mem_wr_en;
    logic [XLEN-1:0]   mem_wr_addr;
    logic [XLEN-1:0]   mem_wr_data;
    logic [3:0]         mem_wr_burst_len;
    logic [2:0]         mem_wr_burst_beat;
    logic               mem_wr_burst_last;
    logic               mem_wr_ready = 1'b1;
    logic               mem_wr_ack   = 1'b0;

    logic               scan_res_valid;
    logic [XLEN-1:0]   scan_res_obj;
    logic [15:0]        scan_res_field;
    logic [XLEN-1:0]   scan_res_ref;
    logic               scan_res_ready = 1'b1;
    logic [XLEN-1:0]   copy_dst_ptr;

    lm1_gc_engine_top u_dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .cmd_valid         (cmd_valid),
        .cmd_op            (cmd_op),
        .cmd_arg0          (cmd_arg0),
        .cmd_arg1          (cmd_arg1),
        .cmd_arg2          (cmd_arg2),
        .cmd_ready         (cmd_ready),
        .busy              (busy),
        .shared_base       (shared_base),
        .shared_limit      (shared_limit),
        .cfg_fwd_override  (cfg_fwd_override),
        .cfg_fwd_base      (cfg_fwd_base),
        .cfg_fwd_end       (cfg_fwd_end),
        .mem_rd_en         (mem_rd_en),
        .mem_rd_addr       (mem_rd_addr),
        .mem_rd_ready      (mem_rd_ready),
        .mem_rd_data       (mem_rd_data),
        .mem_rd_valid      (mem_rd_valid),
        .mem_wr_en         (mem_wr_en),
        .mem_wr_addr       (mem_wr_addr),
        .mem_wr_data       (mem_wr_data),
        .mem_wr_burst_len  (mem_wr_burst_len),
        .mem_wr_burst_beat (mem_wr_burst_beat),
        .mem_wr_burst_last (mem_wr_burst_last),
        .mem_wr_ready      (mem_wr_ready),
        .mem_wr_ack        (mem_wr_ack),
        .scan_res_valid    (scan_res_valid),
        .scan_res_obj      (scan_res_obj),
        .scan_res_field    (scan_res_field),
        .scan_res_ref      (scan_res_ref),
        .scan_res_ready    (scan_res_ready),
        .copy_dst_ptr      (copy_dst_ptr)
    );

    // ---------------------------------------------------------------
    // Dual-region behavioral memory:
    //   Shared heap window:  0x0000_0010_0000 .. +32 KiB (4096 words)
    //   Private heap window: 0x0002_1000_0000 .. +32 KiB (4096 words)
    // Configurable write-ack delay & burst monitoring.
    // ---------------------------------------------------------------
    localparam logic [XLEN-1:0] SH_BASE = 64'h0000_0000_0010_0000;
    localparam logic [XLEN-1:0] PR_BASE = 64'h0000_0002_1000_0000;
    localparam int MEM_WORDS = 4096;

    logic [XLEN-1:0] sh_mem [0:MEM_WORDS-1];
    logic [XLEN-1:0] pr_mem [0:MEM_WORDS-1];

    function automatic logic [XLEN-1:0] mem_read_word(input logic [XLEN-1:0] addr);
        if (addr >= SH_BASE && addr < SH_BASE + 64'(MEM_WORDS * 8))
            return sh_mem[(addr - SH_BASE) >> 3];
        else if (addr >= PR_BASE && addr < PR_BASE + 64'(MEM_WORDS * 8))
            return pr_mem[(addr - PR_BASE) >> 3];
        else
            return 64'hDEAD_BEEF_DEAD_BEEF;
    endfunction

    task automatic mem_write_word(input logic [XLEN-1:0] addr, input logic [XLEN-1:0] val);
        if (addr >= SH_BASE && addr < SH_BASE + 64'(MEM_WORDS * 8))
            sh_mem[(addr - SH_BASE) >> 3] = val;
        else if (addr >= PR_BASE && addr < PR_BASE + 64'(MEM_WORDS * 8))
            pr_mem[(addr - PR_BASE) >> 3] = val;
    endtask

    // Write acknowledgement delay pipeline (1..16 cycles) + monitors
    int   cfg_ack_delay = 1;
    logic [15:0] ack_pipe = 16'd0;
    int   burst8_count = 0;
    int   total_wr_txns = 0;
    int   total_wr_acks = 0;
    int   last_wr_txn_cyc = 0;
    int   last_wr_ack_cyc = 0;
    int   busy_drop_cyc   = 0;
    logic prev_busy       = 1'b0;
    int   cyc             = 0;

    // Copy-then-flip check: record whether any fwd-pointer write occurred
    // while prior destination writes were still unacknowledged.
    int   unacked_dst_writes = 0;
    logic fwd_before_ack_err = 1'b0;

    // Scanner capture buffer
    logic [XLEN-1:0] cap_obj   [0:63];
    logic [15:0]     cap_field [0:63];
    logic [XLEN-1:0] cap_ref   [0:63];
    int              cap_count = 0;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            cyc                <= 0;
            mem_rd_valid       <= 1'b0;
            mem_rd_data        <= '0;
            ack_pipe           <= '0;
            mem_wr_ack         <= 1'b0;
            prev_busy          <= 1'b0;
            unacked_dst_writes <= 0;
        end else begin
            cyc <= cyc + 1;

            // Read responder (1-cycle latency)
            if (mem_rd_en && mem_rd_ready) begin
                mem_rd_valid <= 1'b1;
                mem_rd_data  <= mem_read_word(mem_rd_addr);
            end else begin
                mem_rd_valid <= 1'b0;
            end

            // Write responder + configurable ack delay pipeline
            begin
                logic [15:0] next_pipe;
                logic        fire_txn;
                logic        is_fwd_wr;
                next_pipe = {1'b0, ack_pipe[15:1]};
                fire_txn  = mem_wr_en && mem_wr_ready && mem_wr_burst_last;
                is_fwd_wr = mem_wr_en && mem_wr_ready && is_fwd_header(mem_wr_data);

                if (mem_wr_en && mem_wr_ready) begin
                    mem_write_word(mem_wr_addr, mem_wr_data);
                    if (is_fwd_wr && unacked_dst_writes > 0)
                        fwd_before_ack_err <= 1'b1;
                end

                if (fire_txn) begin
                    total_wr_txns   <= total_wr_txns + 1;
                    last_wr_txn_cyc <= cyc;
                    if (mem_wr_burst_len == 4'd8)
                        burst8_count <= burst8_count + 1;
                    if (cfg_ack_delay <= 1)
                        next_pipe[0] = 1'b1;
                    else
                        next_pipe[cfg_ack_delay - 1] = 1'b1;
                    if (!is_fwd_wr)
                        unacked_dst_writes <= unacked_dst_writes + 1;
                end

                mem_wr_ack <= next_pipe[0];
                if (mem_wr_ack) begin
                    total_wr_acks   <= total_wr_acks + 1;
                    last_wr_ack_cyc <= cyc;
                    if (unacked_dst_writes > 0)
                        unacked_dst_writes <= unacked_dst_writes - 1;
                end
                ack_pipe <= next_pipe;
            end

            // Busy falling edge monitor
            prev_busy <= busy;
            if (prev_busy && !busy)
                busy_drop_cyc <= cyc;

            // Capture scanner results
            if (scan_res_valid && scan_res_ready && cap_count < 64) begin
                cap_obj[cap_count]   <= scan_res_obj;
                cap_field[cap_count] <= scan_res_field;
                cap_ref[cap_count]   <= scan_res_ref;
                cap_count            <= cap_count + 1;
            end
        end
    end

    // Helpers
    function automatic logic [XLEN-1:0] mk_ext_hdr0(input logic [31:0] shape);
        return {8'h00, shape, 16'hFFFF, HDR_EXTENDED, TAG_HEADER};
    endfunction

    function automatic logic [XLEN-1:0] mk_ext_hdr1(input logic [4:0] actual_sub, input logic [47:0] ext_size);
        return {ext_size, 8'h00, actual_sub, TAG_HEADER};
    endfunction

    task automatic run_cmd(
        input logic [3:0]      op,
        input logic [XLEN-1:0] a0,
        input logic [XLEN-1:0] a1,
        input logic [XLEN-1:0] a2
    );
        int guard = 0;
        @(negedge clk);
        cmd_valid = 1'b1;
        cmd_op    = op;
        cmd_arg0  = a0;
        cmd_arg1  = a1;
        cmd_arg2  = a2;
        @(negedge clk);
        cmd_valid = 1'b0;
        // Wait at least 1 cycle then poll until !busy
        @(negedge clk);
        while (busy && guard < 20000) begin
            @(negedge clk);
            guard++;
        end
        // Allow one extra rising edge so the TB busy-drop monitor latches busy_drop_cyc
        @(negedge clk);
        if (busy) begin
            fail_count++;
            $display("  FAIL: engine command op=%0d timed out!", op);
        end
    endtask

    // ---------------------------------------------------------------
    // Main test sequence
    // ---------------------------------------------------------------
    initial begin
        for (int i = 0; i < MEM_WORDS; i++) begin
            sh_mem[i] = '0;
            pr_mem[i] = '0;
        end

        rst_n = 1'b0;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // ===========================================================
        // TEST 1: Scanner — Rule 2 (raw skip) & Extended Headers (+16)
        // ===========================================================
        $display("=== Test 1: Scanner Rev 0.2 (Extended Headers & Raw Skipping) ===");
        begin
            logic [XLEN-1:0] cur = PR_BASE;
            logic [XLEN-1:0] obj_a, obj_f, obj_g, obj_h, obj_i;
            logic [XLEN-1:0] r1 = 64'h0000_0002_1000_4001; // general ref
            logic [XLEN-1:0] r2 = 64'h2000_0002_1000_4021; // cap-tagged ref
            logic [XLEN-1:0] r3 = 64'h0000_0002_1000_4043; // cons ref
            logic [XLEN-1:0] r4 = 64'h0000_0002_1000_4061;
            logic [XLEN-1:0] r5 = 64'h0000_0002_1000_4083;
            logic [XLEN-1:0] r6 = 64'h0000_0002_1000_40A1;
            logic [XLEN-1:0] fake_ref1 = 64'hDEAD_BEEF_1234_5001; // tag 001 in raw slot!
            logic [XLEN-1:0] fake_ref2 = 64'hCAFE_BABE_9876_5003; // tag 011 in raw slot!

            // Obj A: HDR_INSTANCE (size=2): [r1, fixnum(7)]
            obj_a = cur;
            mem_write_word(cur, make_header(HDR_INSTANCE, 16'd2, 32'h11)); cur += 8;
            mem_write_word(cur, r1);                                       cur += 8;
            mem_write_word(cur, tag_fixnum(64'd7));                        cur += 8;

            // Obj B: HDR_BYTEVEC (size=4): length + 3 raw words looking like refs
            mem_write_word(cur, make_header(HDR_BYTEVEC, 16'd4, 32'h12));  cur += 8;
            mem_write_word(cur, tag_fixnum(64'd24));                       cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;
            mem_write_word(cur, fake_ref2);                                cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;

            // Obj C: HDR_BIGNUM (size=2): 2 raw limbs looking like refs
            mem_write_word(cur, make_header(HDR_BIGNUM, 16'd2, 32'h13));   cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;
            mem_write_word(cur, fake_ref2);                                cur += 8;

            // Obj D: HDR_DOUBLE (size=1): raw binary64 looking like ref
            mem_write_word(cur, make_header(HDR_DOUBLE, 16'd1, 32'h14));   cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;

            // Obj E: HDR_FOREIGN (size=2): raw foreign ptr looking like ref
            mem_write_word(cur, make_header(HDR_FOREIGN, 16'd2, 32'h15));  cur += 8;
            mem_write_word(cur, fake_ref2);                                cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;

            // Obj F: HDR_CAP_DESC (size=4): word 0 = r2 (traced), words 1..3 = raw (skipped!)
            obj_f = cur;
            mem_write_word(cur, make_header(HDR_CAP_DESC, 16'd4, 32'h16)); cur += 8;
            mem_write_word(cur, r2);                                       cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;
            mem_write_word(cur, fake_ref2);                                cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;

            // Obj G: HDR_RECORD (size=5): count=2, field1=r3, field2=r4, raw3=fake, raw4=fake
            obj_g = cur;
            mem_write_word(cur, make_header(HDR_RECORD, 16'd5, 32'h17));   cur += 8;
            mem_write_word(cur, tag_fixnum(64'd2));                        cur += 8;
            mem_write_word(cur, r3);                                       cur += 8;
            mem_write_word(cur, r4);                                       cur += 8;
            mem_write_word(cur, fake_ref1);                                cur += 8;
            mem_write_word(cur, fake_ref2);                                cur += 8;

            // Obj H: 2-word HDR_EXTENDED (HDR_VECTOR, ext_size=4, payload at +16)
            obj_h = cur;
            mem_write_word(cur, mk_ext_hdr0(32'h18));                      cur += 8;
            mem_write_word(cur, mk_ext_hdr1(HDR_VECTOR, 48'd4));           cur += 8;
            mem_write_word(cur, tag_fixnum(64'd3));                        cur += 8; // field 0
            mem_write_word(cur, r5);                                       cur += 8; // field 1
            mem_write_word(cur, VAL_NIL);                                  cur += 8; // field 2
            mem_write_word(cur, r6);                                       cur += 8; // field 3

            // Obj I: 2-word HDR_EXTENDED (HDR_RECORD, ext_size=4, payload at +16)
            obj_i = cur;
            mem_write_word(cur, mk_ext_hdr0(32'h19));                      cur += 8;
            mem_write_word(cur, mk_ext_hdr1(HDR_RECORD, 48'd4));           cur += 8;
            mem_write_word(cur, tag_fixnum(64'd1));                        cur += 8; // count = 1
            mem_write_word(cur, r1);                                       cur += 8; // field 1
            mem_write_word(cur, fake_ref1);                                cur += 8; // raw tail
            mem_write_word(cur, fake_ref2);                                cur += 8; // raw tail

            cap_count = 0;
            run_cmd(GC_CMD_SCAN, PR_BASE, cur - PR_BASE, 64'd0);

            check("scanner emitted exact 7 traced refs (zero raw false positives)", cap_count == 7);
            check("tuple 0: Obj A field 0 == r1", cap_obj[0] == obj_a && cap_field[0] == 16'd0 && cap_ref[0] == r1);
            check("tuple 1: HDR_CAP_DESC field 0 == r2 (words 1..3 skipped)",
                  cap_obj[1] == obj_f && cap_field[1] == 16'd0 && cap_ref[1] == r2);
            check("tuple 2: HDR_RECORD field 1 == r3", cap_obj[2] == obj_g && cap_field[2] == 16'd1 && cap_ref[2] == r3);
            check("tuple 3: HDR_RECORD field 2 == r4 (raw tail skipped)",
                  cap_obj[3] == obj_g && cap_field[3] == 16'd2 && cap_ref[3] == r4);
            check("tuple 4: HDR_EXTENDED vector field 1 == r5 (+16 base)",
                  cap_obj[4] == obj_h && cap_field[4] == 16'd1 && cap_ref[4] == r5);
            check("tuple 5: HDR_EXTENDED vector field 3 == r6",
                  cap_obj[5] == obj_h && cap_field[5] == 16'd3 && cap_ref[5] == r6);
            check("tuple 6: HDR_EXTENDED record field 1 == r1 (raw tail skipped)",
                  cap_obj[6] == obj_i && cap_field[6] == 16'd1 && cap_ref[6] == r1);
        end

        // ===========================================================
        // TEST 2: Copier — Extended Header, Preserved Word 1, Rule 3,
        //         Raw Integrity, and 64-Byte (8-Beat) Burst Framing
        // ===========================================================
        $display("=== Test 2: Copier Rev 0.2 (Extended Header, Rule 3, 64B Bursts) ===");
        begin
            logic [XLEN-1:0] src = PR_BASE + 64'h1000;
            logic [XLEN-1:0] dst = SH_BASE + 64'h0000; // 64B-aligned inside [0, 0x0001_0000_0000)
            logic [XLEN-1:0] cur = src;
            logic [XLEN-1:0] obj_vec, obj_ext, obj_cap, obj_bv;
            logic [XLEN-1:0] ext_w0_orig, ext_w1_orig;
            logic [XLEN-1:0] meta_ref1 = 64'hE5A0_0000_0010_2001; // bits [63:51] = 0x1CB4 (nonzero!)
            logic [XLEN-1:0] meta_ref2 = 64'h63C8_0000_0010_2043; // cons ref with metadata
            logic [XLEN-1:0] raw_meta  = 64'hF778_DEAD_BEEF_1231; // raw word with high bits + tag 001

            // Obj 1: 8-word-total vector (1 hdr + 7 payload = 64 bytes -> full 8-beat burst!)
            obj_vec = cur;
            mem_write_word(cur, make_header(HDR_VECTOR, 16'd7, 32'h21)); cur += 8;
            mem_write_word(cur, tag_fixnum(64'd6));                      cur += 8;
            mem_write_word(cur, meta_ref1);                              cur += 8;
            mem_write_word(cur, meta_ref2);                              cur += 8;
            mem_write_word(cur, tag_fixnum(64'd10));                     cur += 8;
            mem_write_word(cur, tag_fixnum(64'd20));                     cur += 8;
            mem_write_word(cur, meta_ref1);                              cur += 8;
            mem_write_word(cur, meta_ref2);                              cur += 8;

            // Obj 2: 2-word HDR_EXTENDED (HDR_RECORD, ext_size=4: count=1, traced ref, 2 raw words)
            obj_ext     = cur;
            ext_w0_orig = mk_ext_hdr0(32'h22);
            ext_w1_orig = mk_ext_hdr1(HDR_RECORD, 48'd4);
            mem_write_word(cur, ext_w0_orig);                            cur += 8;
            mem_write_word(cur, ext_w1_orig);                            cur += 8;
            mem_write_word(cur, tag_fixnum(64'd1));                      cur += 8;
            mem_write_word(cur, meta_ref1);                              cur += 8;
            mem_write_word(cur, raw_meta);                               cur += 8;
            mem_write_word(cur, raw_meta | 64'd3);                       cur += 8;

            // Obj 3: HDR_CAP_DESC (size=4: word 0 traced, words 1..3 raw)
            obj_cap = cur;
            mem_write_word(cur, make_header(HDR_CAP_DESC, 16'd4, 32'h23)); cur += 8;
            mem_write_word(cur, meta_ref2);                                cur += 8;
            mem_write_word(cur, raw_meta);                                 cur += 8;
            mem_write_word(cur, raw_meta ^ 64'h10);                        cur += 8;
            mem_write_word(cur, raw_meta ^ 64'h20);                        cur += 8;

            // Obj 4: HDR_BYTEVEC (size=2: length + 1 raw word with high bits + tag 001)
            obj_bv = cur;
            mem_write_word(cur, make_header(HDR_BYTEVEC, 16'd2, 32'h24));  cur += 8;
            mem_write_word(cur, tag_fixnum(64'd8));                        cur += 8;
            mem_write_word(cur, raw_meta);                                 cur += 8;

            burst8_count       = 0;
            cfg_ack_delay      = 1;
            fwd_before_ack_err = 1'b0;
            run_cmd(GC_CMD_COPY, src, dst, cur - src);

            check("copier dst_ptr matches total copied bytes", copy_dst_ptr == dst + (cur - src));
            check("copier emitted 64-byte (8-beat) aligned write burst", burst8_count >= 1);

            // Check vector in shared heap: Rule 3 cleared [63:51] on refs
            check("shared vector ref1 cleared [63:51]",
                  mem_read_word(dst + 64'd16) == (meta_ref1 & REF_SHARED_MASK));
            check("shared vector ref2 cleared [63:51]",
                  mem_read_word(dst + 64'd24) == (meta_ref2 & REF_SHARED_MASK));
            check("source vector Word 0 has 0xFF forwarding pointer -> dst",
                  mem_read_word(obj_vec) == {8'hFF, dst[55:3], TAG_HEADER});

            // Check 2-word extended record at dst + 64
            begin
                logic [XLEN-1:0] dst_ext = dst + 64'd64;
                check("extended dst Word 0 copied verbatim", mem_read_word(dst_ext) == ext_w0_orig);
                check("extended dst Word 1 copied verbatim", mem_read_word(dst_ext + 8) == ext_w1_orig);
                check("extended record traced field 1 cleared [63:51] in shared heap",
                      mem_read_word(dst_ext + 24) == (meta_ref1 & REF_SHARED_MASK));
                check("extended record raw tail word 2 preserved verbatim (not stripped)",
                      mem_read_word(dst_ext + 32) == raw_meta);
                check("extended record raw tail word 3 preserved verbatim (not stripped)",
                      mem_read_word(dst_ext + 40) == (raw_meta | 64'd3));
                check("extended source Word 0 overwritten with 0xFF fwd -> dst_ext",
                      mem_read_word(obj_ext) == {8'hFF, dst_ext[55:3], TAG_HEADER});
                check("extended source Word 1 PRESERVED INTACT",
                      mem_read_word(obj_ext + 8) == ext_w1_orig);
            end

            // Check HDR_CAP_DESC at dst + 112 (64 + 48)
            begin
                logic [XLEN-1:0] dst_cap = dst + 64'd112;
                check("cap_desc word 0 (target_ref) cleared [63:51] in shared heap",
                      mem_read_word(dst_cap + 8) == (meta_ref2 & REF_SHARED_MASK));
                check("cap_desc raw word 1 preserved verbatim",
                      mem_read_word(dst_cap + 16) == raw_meta);
            end

            // Check HDR_BYTEVEC at dst + 152 (112 + 40)
            begin
                logic [XLEN-1:0] dst_bv = dst + 64'd152;
                check("bytevec raw word preserved verbatim in shared heap",
                      mem_read_word(dst_bv + 16) == raw_meta);
            end

            // Private -> Private copy preserves ref metadata [63:51]
            begin
                logic [XLEN-1:0] p_src = PR_BASE + 64'h2000;
                logic [XLEN-1:0] p_dst = PR_BASE + 64'h2400;
                mem_write_word(p_src,      make_header(HDR_INSTANCE, 16'd1, 32'h30));
                mem_write_word(p_src + 8,  meta_ref1);
                run_cmd(GC_CMD_COPY, p_src, p_dst, 64'd16);
                check("private-heap copy preserves ref metadata bits [63:51]",
                      mem_read_word(p_dst + 8) == meta_ref1);
            end
        end

        // ===========================================================
        // TEST 3: Fixup — 0xFF & Ref Fwd Ptrs, Extended +16, Raw Skip,
        //         and Rule 3 Shared-Heap [63:51] Clearing
        // ===========================================================
        $display("=== Test 3: Fixup Rev 0.2 (0xFF & Ref Fwd, Extended, Raw Skip, Rule 3) ===");
        begin
            logic [XLEN-1:0] fwd_base = PR_BASE + 64'h3000;
            logic [XLEN-1:0] fwd_end  = PR_BASE + 64'h3200;
            logic [XLEN-1:0] tgt1_old = PR_BASE + 64'h3000;
            logic [XLEN-1:0] tgt1_new = SH_BASE + 64'h1000;
            logic [XLEN-1:0] tgt2_old = PR_BASE + 64'h3080;
            logic [XLEN-1:0] tgt2_new = SH_BASE + 64'h1080;

            logic [XLEN-1:0] ref_t1_meta = 64'h6400_0000_0000_0000 | make_ref(tgt1_old, 1'b0);
            logic [XLEN-1:0] ref_t2_meta = 64'hA200_0000_0000_0000 | make_ref(tgt2_old, 1'b1);

            // Install 0xFF forwarding header at tgt1_old and ref fwd ptr at tgt2_old
            mem_write_word(tgt1_old, {8'hFF, tgt1_new[55:3], TAG_HEADER});
            mem_write_word(tgt2_old, make_ref(tgt2_new, 1'b0));

            // Build Shared-Heap fixup region at SH_BASE + 0x2000
            begin
                logic [XLEN-1:0] fx_base = SH_BASE + 64'h2000;
                logic [XLEN-1:0] cur = fx_base;
                logic [XLEN-1:0] o_ext, o_rec, o_cap, o_bv;

                // 2-word extended vector (payload at +16)
                o_ext = cur;
                mem_write_word(cur, mk_ext_hdr0(32'h40));         cur += 8;
                mem_write_word(cur, mk_ext_hdr1(HDR_VECTOR, 48'd2)); cur += 8;
                mem_write_word(cur, ref_t1_meta);                 cur += 8;
                mem_write_word(cur, ref_t2_meta);                 cur += 8;

                // HDR_RECORD (size=4: count=1, field1=ref_t1, raw2=ref_t1, raw3=ref_t2)
                o_rec = cur;
                mem_write_word(cur, make_header(HDR_RECORD, 16'd4, 32'h41)); cur += 8;
                mem_write_word(cur, tag_fixnum(64'd1));           cur += 8;
                mem_write_word(cur, ref_t1_meta);                 cur += 8;
                mem_write_word(cur, ref_t1_meta);                 cur += 8; // raw tail
                mem_write_word(cur, ref_t2_meta);                 cur += 8; // raw tail

                // HDR_CAP_DESC (size=4: word 0=ref_t1, words 1..3 raw pointing to tgt1/tgt2)
                o_cap = cur;
                mem_write_word(cur, make_header(HDR_CAP_DESC, 16'd4, 32'h42)); cur += 8;
                mem_write_word(cur, ref_t1_meta);                 cur += 8;
                mem_write_word(cur, ref_t1_meta);                 cur += 8; // raw
                mem_write_word(cur, ref_t2_meta);                 cur += 8; // raw
                mem_write_word(cur, ref_t1_meta);                 cur += 8; // raw

                // HDR_BYTEVEC (size=2: len + raw word looking like ref_t1)
                o_bv = cur;
                mem_write_word(cur, make_header(HDR_BYTEVEC, 16'd2, 32'h43)); cur += 8;
                mem_write_word(cur, tag_fixnum(64'd8));           cur += 8;
                mem_write_word(cur, ref_t1_meta);                 cur += 8;

                cfg_fwd_override = 1'b1;
                cfg_fwd_base     = fwd_base;
                cfg_fwd_end      = fwd_end;
                run_cmd(GC_CMD_FIXUP, fx_base, cur - fx_base, 64'd0);

                check("shared extended vector +16 updated via 0xFF fwd & [63:51]==0",
                      mem_read_word(o_ext + 16) == make_ref(tgt1_new, 1'b0));
                check("shared extended vector +24 updated via ref fwd & [63:51]==0",
                      mem_read_word(o_ext + 24) == make_ref(tgt2_new, 1'b1));
                check("shared record field 1 updated & [63:51]==0",
                      mem_read_word(o_rec + 16) == make_ref(tgt1_new, 1'b0));
                check("shared record raw tail words 2..3 UNTOUCHED",
                      mem_read_word(o_rec + 24) == ref_t1_meta &&
                      mem_read_word(o_rec + 32) == ref_t2_meta);
                check("shared cap_desc word 0 updated & [63:51]==0",
                      mem_read_word(o_cap + 8) == make_ref(tgt1_new, 1'b0));
                check("shared cap_desc raw words 1..3 UNTOUCHED",
                      mem_read_word(o_cap + 16) == ref_t1_meta &&
                      mem_read_word(o_cap + 24) == ref_t2_meta &&
                      mem_read_word(o_cap + 32) == ref_t1_meta);
                check("shared bytevec raw word UNTOUCHED",
                      mem_read_word(o_bv + 16) == ref_t1_meta);
            end

            // Private-heap fixup preserves metadata bits [63:51]
            begin
                logic [XLEN-1:0] p_fx = PR_BASE + 64'h3400;
                mem_write_word(p_fx,     make_header(HDR_INSTANCE, 16'd1, 32'h44));
                mem_write_word(p_fx + 8, ref_t1_meta);
                run_cmd(GC_CMD_FIXUP, p_fx, 64'd16, 64'd0);
                check("private-heap fixup updates address & preserves [63:51]",
                      mem_read_word(p_fx + 8) == (64'h6400_0000_0000_0000 | make_ref(tgt1_new, 1'b0)));
            end
            cfg_fwd_override = 1'b0;
        end

        // ===========================================================
        // TEST 4: Rule 4 — Multi-Cycle Delayed mem_wr_ack Completion
        // ===========================================================
        $display("=== Test 4: Home-Acknowledged Completion (12-Cycle Delayed mem_wr_ack) ===");
        begin
            logic [XLEN-1:0] src = PR_BASE + 64'h4000;
            logic [XLEN-1:0] dst = PR_BASE + 64'h4400;
            logic [XLEN-1:0] fx  = PR_BASE + 64'h4800;

            mem_write_word(src,      make_header(HDR_VECTOR, 16'd9, 32'h50));
            for (int i = 0; i < 9; i++)
                mem_write_word(src + 64'((i + 1) * 8), tag_fixnum(64'(100 + i)));

            cfg_ack_delay      = 12;
            total_wr_txns      = 0;
            total_wr_acks      = 0;
            fwd_before_ack_err = 1'b0;
            run_cmd(GC_CMD_COPY, src, dst, 64'd80);

            check("copier delayed-ack: all write txns received home ack",
                  total_wr_txns > 0 && total_wr_txns == total_wr_acks);
            check("copier delayed-ack: busy stayed high >= 12 cycles after final write",
                  (busy_drop_cyc - last_wr_txn_cyc) >= 12);
            check("copier delayed-ack: busy dropped only on/after final mem_wr_ack",
                  busy_drop_cyc >= last_wr_ack_cyc);
            check("copier copy-then-flip: forwarding ptr never written before dest acks",
                  !fwd_before_ack_err);

            // Now test Fixup with 12-cycle delayed mem_wr_ack
            mem_write_word(fx,     make_header(HDR_INSTANCE, 16'd1, 32'h51));
            mem_write_word(fx + 8, make_ref(src, 1'b0));
            total_wr_txns = 0;
            total_wr_acks = 0;
            run_cmd(GC_CMD_FIXUP, fx, 64'd16, 64'd0);

            check("fixup delayed-ack: ref updated to dst",
                  mem_read_word(fx + 8) == make_ref(dst, 1'b0));
            check("fixup delayed-ack: all write txns received home ack",
                  total_wr_txns == 1 && total_wr_acks == 1);
            check("fixup delayed-ack: busy stayed high >= 12 cycles after final write",
                  (busy_drop_cyc - last_wr_txn_cyc) >= 12);
            check("fixup delayed-ack: busy dropped only on/after final mem_wr_ack",
                  busy_drop_cyc >= last_wr_ack_cyc);
        end

        $display("");
        $display("GC Engine Rev 0.2 Results: %0d/%0d passed, %0d failed",
                 pass_count, pass_count + fail_count, fail_count);
        if (fail_count == 0)
            $display("ALL TESTS PASSED");
        else
            $display("TESTS FAILED");
        $finish;
    end

endmodule
