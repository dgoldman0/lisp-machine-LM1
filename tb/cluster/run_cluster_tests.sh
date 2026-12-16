#!/bin/bash
# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
# Build the cluster bench (tb/cluster/lm1_cluster_tb.sv) with Verilator and run
# its tests:
#
#   tb/cluster/tests   the message router's tests, on a cluster of two tiles
#                      whose crossbar answers in 4 cycles, the cluster's default
#   tb/cluster/shared  the memory model's tests (spec/05-memory-gc.md section 6),
#                      each on every build its .expected file's first line,
#                      builds=<tiles>x<latency>,..., names
#
# A test's program is <name>.t<k>.hex for tile k, or <name>.hex for every tile;
# a tile with neither gets the bench's HALT.  The .expected lines are checked
# against the bench's output:
#
#   t<tile>.r<n>=<value>              thread 0's register
#   t<tile>.h<k>.r<n>=<value>         thread k's register
#   t<tile>.write_collisions=<n>      at least n cycles in which the tile's core
#   t<tile>.read_collisions=<n>       and the message router met on its queue
#   t0.busy_pct=<n>                   of the cycles a thread of tile 0 had a
#                                     cluster access in flight, at least n per
#                                     cent in which its core did not stall
#
# Usage: tb/cluster/run_cluster_tests.sh
#
# Build products go to tb/build/cluster/<tiles>x<latency>, under
# LM1_CLUSTER_BUILD when it is set.  Verilator builds with LM1_BUILD_JOBS jobs,
# 4 when it is unset.  Exit code 0 if every test passed on every build, 1
# otherwise.

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
BUILD_DIR="${LM1_CLUSTER_BUILD:-$ROOT/tb/build/cluster}"
JOBS="${LM1_BUILD_JOBS:-4}"
MESSAGE_BUILD=2x4

WARN="-Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Wno-UNUSEDPARAM -Wno-UNOPTFLAT \
      -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-CASEINCOMPLETE \
      -Wno-BLKANDNBLK -Wno-INITIALDLY -Wno-SYNCASYNCNET \
      -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-PINMISSING \
      -Wno-GENUNNAMED -Wno-VARHIDDEN -Wno-BLKSEQ -Wno-MULTIDRIVEN"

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
    $SCRIPT_DIR/lm1_cluster_tb.sv"

# The builds every test needs
builds_of() {   # <expected file>: the builds its first line names
    local first
    first=$(head -1 "$1")
    case "$first" in
        builds=*) echo "${first#builds=}" | tr ',' ' ' ;;
        *)        echo "$MESSAGE_BUILD" ;;
    esac
}

BUILDS="$MESSAGE_BUILD"
for expected in "$SCRIPT_DIR/shared"/*.expected; do
    [ -f "$expected" ] || continue
    BUILDS="$BUILDS $(builds_of "$expected")"
done
BUILDS=$(echo "$BUILDS" | tr ' ' '\n' | sort -u | tr '\n' ' ')

build() {   # <tiles>x<latency>
    local cfg="$1" dir="$BUILD_DIR/$1"
    local tiles="${cfg%x*}" latency="${cfg#*x}"
    mkdir -p "$dir"
    echo "=== Building lm1_cluster_tb: $tiles tiles, crossbar latency $latency ==="
    ( cd "$dir" && verilator --binary --timing -j "$JOBS" --timescale 1ns/1ps $WARN \
          -GN_TILES="$tiles" -GXBAR_LATENCY="$latency" \
          --top-module lm1_cluster_tb $SRC > build.log 2>&1 ) || {
        echo "BUILD FAILED (see $dir/build.log)"
        tail -20 "$dir/build.log"
        exit 1
    }
}

for cfg in $BUILDS; do build "$cfg"; done

TOTAL=0
PASSED=0
FAIL_LIST=""

# run_test <dir> <name> <build>
run_test() {
    local dir="$1" name="$2" cfg="$3"
    local tiles="${cfg%x*}" sim="$BUILD_DIR/$cfg/obj_dir/Vlm1_cluster_tb"
    local expected="$dir/$name.expected" args=() output ok line got want
    TOTAL=$((TOTAL + 1))
    for ((t = 0; t < tiles; t++)); do
        if [ -f "$dir/$name.t$t.hex" ]; then args+=("+HEX$t=$dir/$name.t$t.hex")
        elif [ -f "$dir/$name.hex" ]; then args+=("+HEX$t=$dir/$name.hex"); fi
    done
    output=$(cd "$BUILD_DIR/$cfg" && "$sim" "${args[@]}" 2>&1)
    if echo "$output" | grep -q "^TIMEOUT"; then
        echo "FAIL $name [$cfg] — $(echo "$output" | grep '^TIMEOUT')"
        FAIL_LIST="$FAIL_LIST $name[$cfg]"
        return
    fi
    ok=1
    while IFS='=' read -r key val; do
        [ "$key" = builds ] && continue
        local tile="${key%%.*}" what="${key#*.}"
        tile="${tile#t}"
        case "$what" in
        write_collisions|read_collisions)
            line=$(echo "$output" | grep "^TILE $tile COLLISIONS ")
            if [ "$what" = write_collisions ]; then got=$(echo "$line" | awk '{print $5}')
            else got=$(echo "$line" | awk '{print $7}'); fi
            if [ -z "$got" ] || [ "$got" -lt $((val)) ]; then
                echo "FAIL $name [$cfg] — tile $tile: ${what%_collisions} collisions $got, fewer than $((val))"
                ok=0
            fi
            ;;
        busy_pct)
            line=$(echo "$output" | grep "^TILE 0 WAITING ")
            local waiting busy pct
            waiting=$(echo "$line" | awk '{print $4}')
            busy=$(echo "$line" | awk '{print $6}')
            pct=$(( waiting > 0 ? busy * 100 / waiting : 0 ))
            echo "      [$cfg] tile 0: $busy of $waiting cycles with an access in flight busy ($pct%)"
            if [ "$pct" -lt $((val)) ]; then
                echo "FAIL $name [$cfg] — tile 0 busy $pct% while a thread waited, under $((val))%"
                ok=0
            fi
            ;;
        h*.r*)
            local thread="${what%%.*}" reg="${what#*.r}"
            thread="${thread#h}"
            want=$(printf '%016x' "$val")
            got=$(echo "$output" | grep "^TILE $tile H$thread REG r$reg = " | awk '{print $7}')
            if [ "$got" != "$want" ]; then
                echo "FAIL $name [$cfg] — tile $tile thread $thread r$reg: expected=$want actual=$got"
                ok=0
            fi
            ;;
        *)
            local reg="${what#r}"
            want=$(printf '%016x' "$val")
            got=$(echo "$output" | grep "^TILE $tile REG r$reg = " | awk '{print $6}')
            if [ "$got" != "$want" ]; then
                echo "FAIL $name [$cfg] — tile $tile r$reg: expected=$want actual=$got"
                ok=0
            fi
            ;;
        esac
    done < "$expected"
    if [ "$ok" = 1 ]; then
        echo "PASS $name [$cfg] ($(echo "$output" | grep '^CLUSTER halted' | sed 's/.*after //'))"
        PASSED=$((PASSED + 1))
    else
        FAIL_LIST="$FAIL_LIST $name[$cfg]"
    fi
}

for expected in "$SCRIPT_DIR/tests"/*.expected; do
    run_test "$SCRIPT_DIR/tests" "$(basename "$expected" .expected)" "$MESSAGE_BUILD"
done
for expected in "$SCRIPT_DIR/shared"/*.expected; do
    [ -f "$expected" ] || continue
    for cfg in $(builds_of "$expected"); do
        run_test "$SCRIPT_DIR/shared" "$(basename "$expected" .expected)" "$cfg"
    done
done

echo ""
echo "Results: $PASSED/$TOTAL passed"
if [ "$PASSED" != "$TOTAL" ]; then
    echo "Failed tests:$FAIL_LIST"
    exit 1
fi
exit 0
