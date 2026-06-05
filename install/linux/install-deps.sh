#!/usr/bin/env bash
set -euo pipefail

sudo apt update

sudo apt install -y \
  build-essential \
  cmake \
  git \
  libglfw3-dev \
  libgl1-mesa-dev