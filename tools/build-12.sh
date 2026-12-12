#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
: "${IDF_PATH:?ESP-IDF v5.5.3 export.shを読み込んでください}"
idf.py --version | grep -q 'v5.5.3'
mkdir -p checks12
npm run build --prefix web12
cp web12/dist/index.html firmware12/main/pendant.html
idf.py -C firmware12 -B build-12 -D SDKCONFIG=sdkconfig.12 -D 'SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.mcpwm.defaults' build 2>&1 | tee checks12/build-12-final.log
idf.py -C firmware12 -B build-12 -D SDKCONFIG=sdkconfig.12 size > checks12/size-12.log
