#!/bin/bash
# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
# Build and run the 2-Cluster NoC + Leviathan Chiplet Top-Level Verilator bench.
#
# Usage: tb/soc/run_soc_tests.sh
#
# Build products go to tb/build/soc (or LM1_SOC_BUILD). Exit code 0 on pass.

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
BUILD_DIR="${LM1_SOC_BUILD:-$ROOT/tb/build/soc}"
JOBS="${LM1_BUILD_JOBS:-4}"

WARN="-Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Wno-UNUSEDPARAM -Wno-UNOPTFLAT \
      -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-CASEINCOMPLETE \
      -Wno-BLKANDNBLK -Wno-INITIALDLY -Wno-SYNCASYNCNET \
      -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-PINMISSING \
      -Wno-GENUNNAMED -Wno-VARHIDDEN -Wno-BLKSEQ"

SRC="$ROOT/rtl/core/lm1_pkg.sv \
    $ROOT/rtl/tech/lm1_clock_gate.sv $ROOT/rtl/tech/lm1_sram_sp.sv \
    $ROOT/rtl/tech/lm1_sram_dp.sv \
    $ROOT/rtl/core/lm1_decoder.sv $ROOT/rtl/core/lm1_regfile.sv \
    $ROOT/rtl/core/lm1_alu.sv $ROOT/rtl/core/lm1_branch.sv \
    $ROOT/rtl/core/lm1_lsu.sv $ROOT/rtl/core/lm1_icache.sv \
    $ROOT/rtl/core/lm1_tmpl_table.sv $ROOT/rtl/core/lm1_ic_table.sv \
    $ROOT/rtl/core/lm1_msg_queue.sv $ROOT/rtl/core/lm1_perf_counters.sv \
    $ROOT/rtl/core/lm1_control.sv $ROOT/rtl/core/lm1_cpu.sv \
    $ROOT/rtl/gc/lm1_gc_scanner.sv $ROOT/rtl/gc/lm1_gc_copier.sv \
    $ROOT/rtl/gc/lm1_gc_fixup.sv $ROOT/rtl/gc/lm1_gc_engine_top.sv \
    $ROOT/rtl/tile/lm1_tile.sv \
    $ROOT/rtl/cluster/lm1_crossbar.sv $ROOT/rtl/cluster/lm1_cluster.sv \
    $ROOT/rtl/link/lm1_link.sv $ROOT/rtl/link/lm1_link_boot.sv \
    $ROOT/rtl/noc/lm1_noc.sv \
    $ROOT/rtl/soc/lm1_chiplet_top.sv \
    $SCRIPT_DIR/lm1_chiplet_top_tb.sv"

mkdir -p "$BUILD_DIR"
echo "=== Building lm1_chiplet_top_tb ==="
( cd "$BUILD_DIR" && verilator --binary --timing -j "$JOBS" --timescale 1ns/1ps $WARN \
      --top-module lm1_chiplet_top_tb $SRC > build.log 2>&1 ) || {
    echo "BUILD FAILED (see $BUILD_DIR/build.log)"
    tail -30 "$BUILD_DIR/build.log"
    exit 1
}

echo "=== Running lm1_chiplet_top_tb ==="
OUT="$("$BUILD_DIR/obj_dir/Vlm1_chiplet_top_tb" 2>&1)"
echo "$OUT"
if ! echo "$OUT" | grep -q "ALL TESTS PASSED"; then
    exit 1
fi
exit 0
