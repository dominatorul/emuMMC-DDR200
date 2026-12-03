#!/bin/sh
# Host tests: the real driver sources compiled against small hardware
# models, with AddressSanitizer and UndefinedBehaviorSanitizer.
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT HUP INT TERM

for test in lifecycle stream cache; do
    "${CC:-clang}" -std=gnu2x -O1 -g -ffunction-sections -fdata-sections \
        -fsanitize=address,undefined -DINNER_HEAP_SIZE=0x8000 \
        "tests/test_ddr200_$test.c" -Wl,--gc-sections -o "$out/$test"
    ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1 "$out/$test"
done
