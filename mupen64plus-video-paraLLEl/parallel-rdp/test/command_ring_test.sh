#!/bin/sh
# command_ring_test.sh: builds and runs command_ring_test.cpp, in seconds, with the host's compiler
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "${out:?}"' EXIT
apple=
[ "$(uname)" != Darwin ] || apple="-framework AudioToolbox -framework CoreFoundation"
"${CXX:-c++}" -std=c++14 -O1 -g ${SANITIZE:+-fsanitize=$SANITIZE} -DGRANITE_VULKAN_MT \
  -Iparallel-rdp -Ivulkan -Iutil -Ivolk -Ivulkan-headers/include \
  test/command_ring_test.cpp parallel-rdp/command_ring.cpp util/thread_id.cpp util/logging.cpp -lpthread $apple -o "$out/test"
"$out/test"
