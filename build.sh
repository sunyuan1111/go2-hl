#!/bin/bash
set -eu
mj=$(python -c 'import mujoco,os;print(os.path.dirname(mujoco.__file__))')
g++ -std=c++17 -O3 -Wall sim.cpp -I"$mj/include" "$mj"/libmujoco.so.* -Wl,-rpath,"$mj" -o sim.tmp
mv sim.tmp sim
