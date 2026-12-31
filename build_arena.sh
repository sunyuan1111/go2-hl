#!/bin/bash
set -eu
mj=$(python -c 'import mujoco,os;print(os.path.dirname(mujoco.__file__))')
g++ -std=c++17 -O3 -Wall arena.cpp -I"$mj/include" "$mj"/libmujoco.so.* -Wl,-rpath,"$mj" -o out/arena.tmp
mv out/arena.tmp out/arena
