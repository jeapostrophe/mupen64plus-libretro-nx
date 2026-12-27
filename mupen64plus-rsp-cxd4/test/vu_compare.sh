#!/bin/sh
# vu_compare.sh [TRIALS]: CXD4's plain C vector unit, and what a program compiled ahead of time is made of (aot.h),
# each against its NEON one, instruction by instruction, on an arm64 Mac: seconds for 100,000 trials an instruction. The NEON side has the iOS build's optimization.
set -eu
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "${out:?}"' EXIT
F="-std=gnu11 -DNDEBUG -fsigned-char -ffast-math -fno-strict-aliasing -fomit-frame-pointer -fvisibility=hidden -fcommon -DM64P_PLUGIN_API -D__LIBRETRO__
  -I../../mupen64plus-core/src/api -I../../mupen64plus-core/src -I../../custom/mupen64plus-core -I../../libretro-common/include -I../../mupen64plus-core/subprojects/md5 -w -dynamiclib -undefined dynamic_lookup"
# shellcheck disable=SC2086
"${CC:-cc}" -O3 $F body.c -o "$out/c.dylib"
# shellcheck disable=SC2086
"${CC:-cc}" -O3 -Ofast $F -DUSE_SSE2NEON body.c -o "$out/neon.dylib"
"${CC:-cc}" -std=gnu11 -O3 -fno-strict-aliasing -fvisibility=hidden -w -dynamiclib aot_body.c -o "$out/aot.dylib"
"${CC:-cc}" -O2 vu_compare.c -o "$out/compare"
"$out/compare" "$out/c.dylib" "$out/neon.dylib" "${1:-100000}"
"$out/compare" "$out/aot.dylib" "$out/neon.dylib" "${1:-100000}"
