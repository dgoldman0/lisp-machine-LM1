<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Test Gap Analysis & Closure Record

_Originated 2026-02-17 from an RTL review of all modules, FSM states, opcodes, and GC engine logic; updated 2026-12-30 after closing all open RTL and testbench gaps for release `0.1.0`._

---

## Status Summary

Every item tracked in this review (`P0-3`, `P0-16`, `P1-2`, `P2-2`, `P2-4`, `P2-5`, `P2-6`, `P2-12`, `P3-2`, `P3-3`, `P3-4`, `P3-5`, `P3-6`) is now resolved and covered by automated Verilator RTL and C++ chiplet benches:

| ID | Topic | Status | Verification |
|----|-------|--------|--------------|
| **P0-3** | I-Cache invalidation (`CTL_ICACHE_FLUSH = 0x0E`) | **Closed** | Added Supervisor-only `CTL_ICACHE_FLUSH` (`0x0E`) invalidating `lm1_icache` (`rtl/core/` + `rtl/target/xilinx7/`) and matching C++/ASM/spec definitions; verified in `tb/tests/70_icache_flush`, `tb/run_diff_streams.py`, and `emu/tests/test_runtime_image.py`. |
| **P0-16** | `CALL.IC` / `TAILCALL.IC` hit path | **Closed** | Replaced 64-entry FF CAM with 64-entry 2-way SRAM IC table (`rtl/core/lm1_ic_table.sv`) and aligned lookup/dispatch timing; verified in `tb/tests/65_ic_sram_and_mul`. |
| **P1-2** | `SEND` to full hardware queue (512 entries) | **Closed** | Verified 512 `SEND`s, 513th `SEND` trapping `TRAP_QUEUE_FULL` (`0x30`), 512 FIFO `RECV`s, and empty `TRY.RECV` in `tb/tests/66_queue_full` (RTL + C++). |
| **P2-2** | `CALL.IC` / `TAILCALL.IC` / `IC.INSTALL` coverage | **Closed** | Covered miss, install, 2-way set coexistence, in-place update, `TAILCALL.IC`, and IC perf counters in `tb/tests/65_ic_sram_and_mul`. |
| **P2-4** | Fail-closed double-trap halt | **Closed** | A second trap raised while `in_trap == 1` now halts only the faulting thread fail-closed without re-entering trap dispatch or overwriting original `trap_pc`, `trap_cause`, or `saved_priv_mode` (`rtl/core/lm1_control.sv`, `chiplet/src/execute.cpp`, `spec/02-isa.md`, `spec/03-core.md`); verified in `tb/tests/71_double_trap_halt`, `emu/tests/test_phase3.py`, and multi-thread isolation on Cluster 0 Tile 1 in `tb/soc/lm1_chiplet_top_tb.sv`. |
| **P2-5** | `ERET` / `ERET.NEXT` outside trap handler | **Closed** | Verified both trap `TRAP_UNIMPLEMENTED` (`0x7E`) at their own PC in `tb/tests/67_eret_outside_trap` (RTL + C++) and `emu/tests/test_phase3.py`. |
| **P2-6** | Zero trap vector halts cleanly | **Closed** | Verified halt without executing post-trap instructions and preserved `trap_cause`/`trap_pc` in `tb/tests/68_zero_trap_halt` (RTL + C++). |
| **P2-12** | `CMP.TAGGED` identity and cross-tag mismatch traps | **Closed** | Verified `NIL`/`T`/ref/cons same-tag identity (`0` / `+2`) and cons-vs-ref, fixnum-vs-special, ref-vs-fixnum `TRAP_TYPE_MISMATCH` (`0x04`) in `tb/tests/69_cmp_tagged_types` (RTL + C++). |
| **P3-2** | GC movement engine integration (scanner, copier, fixup) | **Closed** | Dedicated Rev 0.2 GC engine bench `tb/gc/lm1_gc_tb.sv` (40/40 assertions covering extended headers, raw skips, 64-byte bursts, shared-heap `[63:51]` clearing, and delayed home-ack completion) plus cluster-attached execution in `tb/soc/lm1_chiplet_top_tb.sv`. |
| **P3-3** | `FENCE.GC` stall while `gc_engine_busy == 1` | **Closed** | Verified Cluster 1 Tile 2 stalling in `S_FENCE_GC` while Cluster 1's GC scanner runs (`gc_busy == 1`) and resuming only once idle in `tb/soc/lm1_chiplet_top_tb.sv`. |
| **P3-4** | Scanner result FIFO (`SYS_SCAN_COUNT`, `HEAD_OBJ`, `HEAD_FIELD`, `POP_REF`) | **Closed** | Verified end-to-end `ENQ.SCAN` → `FENCE.GC` → `SYS_SCAN_*` FIFO drain from Cluster 1 Tile 2 in `tb/soc/lm1_chiplet_top_tb.sv`. |
| **P3-5** | Tile clock gating while halted + external message receipt | **Closed** | Verified halted Cluster 1 Tile 3 keeps `lm1_clock_gate` gated (`>100` halted cycles, minimal core clock delta) while receiving an external `SEND` into Q0 in `tb/soc/lm1_chiplet_top_tb.sv`. |
| **P3-6** | Inter-cluster / external message queue injection via NoC | **Closed** | Verified cross-cluster VC0/VC1 RMQ routing, out-of-range `TRAP_NO_ROUTE`, and MegaPad host-link doorbells into Cluster 0 Tile 0 Q0/Q1 in `tb/soc/lm1_chiplet_top_tb.sv` and `tb/link/lm1_megapad_chiplet_top_tb.sv`. |
