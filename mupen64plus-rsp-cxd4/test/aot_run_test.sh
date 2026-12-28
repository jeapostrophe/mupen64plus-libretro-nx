#!/bin/sh
# aot_run_test.sh: builds and runs aot_run_test.c, on an arm64 Mac, in seconds.
set -eu
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "${out:?}"' EXIT
"${CC:-cc}" -std=gnu11 -O2 -fsigned-char -fno-strict-aliasing -fcommon -w -DUSE_SSE2NEON -DM64P_PLUGIN_API -D__LIBRETRO__ \
  -I../../mupen64plus-core/src/api -I../../mupen64plus-core/src -I../../custom/mupen64plus-core -I../../libretro-common/include \
  -I../../mupen64plus-core/subprojects/md5 -undefined dynamic_lookup aot_run_test.c -o "$out/test"
"$out/test"
