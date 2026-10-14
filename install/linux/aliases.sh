#!/usr/bin/env bash

# USAGE: source ~/vbd-physics/install/linux/aliases.sh

# Resolve project root based on this file's location:
# install/linux/aliases.sh -> project root is ../..
VBD_PHYSICS_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export VBD_PHYSICS_ROOT="$(cd -- "${VBD_PHYSICS_SCRIPT_DIR}/../.." && pwd)"

alias build='bash "$VBD_PHYSICS_ROOT/install/linux/build.sh"'
alias test='bash "$VBD_PHYSICS_ROOT/install/linux/test.sh"'
alias run='bash "$VBD_PHYSICS_ROOT/install/linux/run.sh"'
alias retest='bash "$VBD_PHYSICS_ROOT/install/linux/retest.sh"'
alias lines='find src -type f \
  \( -name "*.cpp" -o -name "*.h" -o -name "*.hpp" -o -name "*.c" -o -name "*.vert" -o -name "*.frag" -o -name "*.comp" \) \
  -print0 | xargs -0 wc -l'

echo "VBD Physics aliases loaded:"
echo "  vbd-physics-build"
echo "  vbd-physics-run"