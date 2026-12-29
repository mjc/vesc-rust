#!/bin/sh
# sh crates/float-out-boy/parity/generate.sh /path/to/refloat > /tmp/trace.csv
set -eu
# Pin just the source files used by the trace.
src_tree=bffb98f287493fd1b1e57eda5d4863d164871aa2
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
git -C "${1:?pass a Refloat repository}" archive --prefix=src/ "$src_tree" > "$work/source.tar"
tar -xf "$work/source.tar" -C "$work"
# Only the fault type, tick type and rate are needed by the transitive firmware headers.
cat > "$work/vesc_c_if.h" <<'HEADER'
#pragma once
#include <stdint.h>
typedef uint32_t systime_t;
typedef int mc_fault_code;
#define SYSTEM_TICK_RATE_HZ 10000
HEADER
cc -std=gnu11 -O2 -ffp-contract=off -I"$work" -I"$work/src" \
    "$(dirname "$0")/trace.c" "$work/src/lib/utils.c" \
    "$work/src/filters/ema.c" "$work/src/filters/smooth_setpoint.c" \
    "$work/src/pid.c" "$work/src/booster.c" "$work/src/atr.c" \
    "$work/src/brake_tilt.c" "$work/src/torque_tilt.c" "$work/src/turn_tilt.c" \
    -lm -o "$work/trace"
"$work/trace"
