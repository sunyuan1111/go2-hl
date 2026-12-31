#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p out
g++ -O3 -shared -fPIC -std=c++17 real/v0_bridge.cpp -o out/libv0_policy.so
g++ -O3 -shared -fPIC -std=c++17 real/avoid_long_bridge.cpp -o out/libavoid_long.so
echo "Built out/libv0_policy.so and out/libavoid_long.so"
