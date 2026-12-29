#!/bin/bash
# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
# Build and run the Revision 0.2 GC Movement Engine Verilator bench.
#
# Usage: tb/gc/run_gc_tests.sh
#
# Build products go to tb/build/gc (or LM1_GC_BUILD). Exit code 0 on pass.

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
BUILD_DIR="${LM1_GC_BUILD:-$ROOT/tb/build/gc}"
JOBS="${LM1_BUILD_JOBS:-4}"

WARN="-Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Wno-UNUSEDPARAM -Wno-UNOPTFLAT \
      -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-CASEINCOMPLETE \
      -Wno-BLKANDNBLK -Wno-INITIALDLY -Wno-SYNCASYNCNET \
      -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-PINMISSING \
      -Wno-GENUNNAMED -Wno-VARHIDDEN -Wno-BLKSEQ"

SRC="$ROOT/rtl/core/lm1_pkg.sv \
    $ROOT/rtl/gc/lm1_gc_scanner.sv \
    $ROOT/rtl/gc/lm1_gc_copier.sv \
    $ROOT/rtl/gc/lm1_gc_fixup.sv \
    $ROOT/rtl/gc/lm1_gc_engine_top.sv \
    $SCRIPT_DIR/lm1_gc_tb.sv"

mkdir -p "$BUILD_DIR"
echo "=== Building lm1_gc_tb ==="
( cd "$BUILD_DIR" && verilator --binary --timing -j "$JOBS" --timescale 1ns/1ps $WARN \
      --top-module lm1_gc_tb $SRC > build.log 2>&1 ) || {
    echo "BUILD FAILED (see $BUILD_DIR/build.log)"
    tail -30 "$BUILD_DIR/build.log"
    exit 1
}

echo "=== Running lm1_gc_tb ==="
OUT="$("$BUILD_DIR/obj_dir/Vlm1_gc_tb" 2>&1)"
echo "$OUT"
if ! echo "$OUT" | grep -q "ALL TESTS PASSED"; then
    exit 1
fi
exit 0
