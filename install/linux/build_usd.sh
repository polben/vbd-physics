#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

USD_ROOT="${PROJECT_ROOT}/external/OpenUSD"
USD_BUILD="${USD_ROOT}/build"
USD_INSTALL="${USD_ROOT}/install"

cd "$USD_ROOT"

cmake -S . -B "$USD_BUILD" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$USD_INSTALL" \
    -DPXR_BUILD_TESTS=OFF \
    -DPXR_BUILD_EXAMPLES=OFF \
    -DPXR_ENABLE_PYTHON_SUPPORT=OFF \
    -DPXR_BUILD_IMAGING=OFF

cmake --build "$USD_BUILD" -j"$(nproc)"
cmake --install "$USD_BUILD"