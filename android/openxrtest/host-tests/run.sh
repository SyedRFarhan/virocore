#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd "$(dirname "$0")/../../.." && pwd)"
test_dir="$repo_root/android/openxrtest/host-tests"
work_dir="$(mktemp -d)"
trap 'rm -rf "$work_dir"' EXIT
loader="$repo_root/android/openxr_sdk/maven/org/khronos/openxr/openxr_loader_for_android/1.1.58/openxr_loader_for_android-1.1.58.aar"
unzip -q "$loader" 'prefab/modules/headers/include/*' -d "$work_dir"
"${CXX:-clang++}" -std=c++14 -pthread \
  -I"$work_dir/prefab/modules/headers/include" -I"$test_dir" \
  -I"$repo_root/android/sharedCode/src/main/cpp" \
  "$test_dir/raycaster_test.cpp" \
  "$repo_root/android/sharedCode/src/main/cpp/VROEnvironmentRaycasterOpenXR.cpp" \
  -o "$work_dir/raycaster-tests"
"$work_dir/raycaster-tests"
