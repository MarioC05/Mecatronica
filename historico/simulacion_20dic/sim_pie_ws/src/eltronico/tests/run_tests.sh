#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT
for source in "$root"/tests/test_*.cpp; do
  name="$(basename "$source" .cpp)"
  echo "--- $name"
  "${CXX:-g++}" -std=c++17 -Wall -Wextra -Wpedantic -Werror \
    -I"$root/include" "$root/src/eltronico/ControlCore.cpp" "$source" -o "$build/$name"
  "$build/$name"
done
