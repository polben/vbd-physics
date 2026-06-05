#!/usr/bin/env bash

# USAGE: source ~/vbd-physics/install/linux/aliases.sh

# Resolve project root based on this file's location:
# install/linux/aliases.sh -> project root is ../..
VBD_PHYSICS_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export VBD_PHYSICS_ROOT="$(cd -- "${VBD_PHYSICS_SCRIPT_DIR}/../.." && pwd)"

alias vbd-physics-install='bash "$VBD_PHYSICS_ROOT/install/linux/install-deps.sh"'
alias vbd-physics-build='bash "$VBD_PHYSICS_ROOT/install/linux/build.sh"'
alias vbd-physics-run='bash "$VBD_PHYSICS_ROOT/install/linux/run.sh"'
alias vbd-physics-cd='cd "$VBD_PHYSICS_ROOT"'

echo "VBD Physics aliases loaded:"
echo "  vbd-physics-install"
echo "  vbd-physics-build"
echo "  vbd-physics-run"
echo "  vbd-physics-cd"