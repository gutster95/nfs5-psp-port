#!/bin/bash
# Build inside WSL (GT2PSPDev): bash build.sh            development build (debug overlay, debug keys, screenshots)
#                                bash build.sh RELEASE=1  release build -> build/release/EBOOT.PBP (tools/make_release.py)
set -e
export PSPDEV=/opt/pspdev
export PATH=$PSPDEV/bin:$PATH
cd "$(dirname "$0")/src"
make clean >/dev/null 2>&1 || true
make "$@"
if [ "$1" = "RELEASE=1" ]; then
    mkdir -p ../../build/release
    cp EBOOT.PBP ../../build/release/EBOOT.PBP
    echo "release EBOOT -> build/release/EBOOT.PBP"
fi
