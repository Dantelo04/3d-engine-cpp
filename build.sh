#!/usr/bin/env bash
# Compilar y ejecutar en Linux.
# Dependencias (Ubuntu/Debian):
#   sudo apt install build-essential cmake libglfw3-dev
#   (o, sin libglfw3-dev: libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libgl-dev)
set -e
cd "$(dirname "$0")"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/MotorFisicasRT "$@"
