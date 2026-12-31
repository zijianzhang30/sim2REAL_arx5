#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
sdk="$(realpath "${1:?Pass the Orbbec ros_astra_camera include directory}")"
lib="$sdk/openni2_redist/x64"
dst=".venv/lib/r5-openni"
mkdir -p .venv/bin "$dst/OpenNI2/Drivers"
cp "$lib"/{libOpenNI2.so,OpenNI.ini} "$dst/"
cp "$lib"/OpenNI2/Drivers/{liborbbec.so,orbbec.ini} "$dst/OpenNI2/Drivers/"
g++ -std=c++17 -O2 -Wall -isystem "$sdk/openni2" scripts/r5_calibration/overview.cpp -L"$dst" -Wl,-rpath,'$ORIGIN/../lib/r5-openni' -lOpenNI2 -o .venv/bin/r5-overview
