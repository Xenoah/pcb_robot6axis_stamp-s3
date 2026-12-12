#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mode=${1:-mcpwm}
case "$mode" in mcpwm|ledc|oled-study) ;; *) echo 'mode: mcpwm | ledc | oled-study' >&2; exit 2;; esac
: "${IDF_PATH:?Source ESP-IDF v5.5.3 export.sh first}"
idf.py --version | grep -q 'v5.5.3'
mkdir -p checks
# A distinct sdkconfig and build directory prevent stale option carry-over.
idf.py -C firmware -B "build-$mode" -D "SDKCONFIG=sdkconfig.$mode" -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.$mode.defaults" build 2>&1 | tee "checks/build-$mode.log"
idf.py -C firmware -B "build-$mode" -D "SDKCONFIG=sdkconfig.$mode" size > "checks/size-$mode.log"
