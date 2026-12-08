#!/bin/bash
# Build the basic jalousie firmware. Needs ESP-IDF v5.3 in ~/esp/esp-idf and esp-matter in ~/esp/esp-matter.
# Usage: ./build.sh [parallel jobs, default 2]
set -e
cd "$(dirname "$0")"
# ESP-IDF v5.3 needs Python 3.11 here (the system Python is newer)
export PATH=~/esp/py311bin:$PATH
. ~/esp/py311-venv/bin/activate
export IDF_PATH=~/esp/esp-idf
. $IDF_PATH/export.sh >/dev/null
. ~/esp/esp-matter/export.sh >/dev/null
[ -f sdkconfig ] || idf.py set-target esp32s3     # first build: creates sdkconfig from sdkconfig.defaults
cmake --build build -- -j"${1:-2}"
