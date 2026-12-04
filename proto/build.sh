#!/bin/bash
# Build the prototype inside WSL (GT2PSPDev): bash build.sh
set -e
export PSPDEV=/opt/pspdev
export PATH=$PSPDEV/bin:$PATH
cd "$(dirname "$0")/src"
make clean >/dev/null 2>&1 || true
make
