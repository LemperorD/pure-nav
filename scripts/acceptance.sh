#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_dir"
report_dir="$repo_dir/build/standalone/acceptance"
mkdir -p "$report_dir"
cmake --preset standalone 2>&1 | tee "$report_dir/configure.log"
cmake --build --preset standalone 2>&1 | tee "$report_dir/build.log"
ctest --test-dir build/standalone --output-on-failure --output-junit "$report_dir/ctest.xml" 2>&1 | tee "$report_dir/tests.log"
