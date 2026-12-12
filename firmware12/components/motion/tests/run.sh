#!/usr/bin/env sh
set -eu
dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
bin=$(mktemp)
trap 'rm -f "$bin"' EXIT INT TERM
"${CXX:-c++}" -std=c++17 -O2 -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Werror \
  ${MR6_EXTRA_CXXFLAGS:-} -I"$dir/include" "$dir/kinematics.cpp" "$dir/controller.cpp" "$dir/tests/motion_test.cpp" -o "$bin"
"$bin"
