#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

cd "$PROJECT_ROOT"

# Make sure submodules such as external/imgui are available
git submodule update --init --recursive

cmake -S . -B build
cmake --build build