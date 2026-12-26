#!/usr/bin/env bash
# Linux / WSL. Compile the offline fixture instead of the robot entry point.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build/pitch_checks
fixture=infantry_tunnel_pitch_test
if [[ ${1:-} == dynamics ]]; then
    fixture=infantry_tunnel_pitch_dynamics
    shift
fi
mapfile -t sources < <(find src -name '*.cc' ! -path src/main.cc)
"${CXX:-g++}" -std=c++23 -pthread -DCONFIG_INFANTRY_TUNNEL=1 -I3rdparty/include -Iinclude \
    -Iinclude/{chassis,configs,control,device,device/referee,gimbal,io,logger,robot_controller,shoot,utils} \
    "tests/$fixture.cc" "${sources[@]}" \
    3rdparty/src-serial/src/{serial.cc,impl/unix.cc,impl/list_ports/list_ports_linux.cc} \
    -o "build/pitch_checks/$fixture"
"build/pitch_checks/$fixture" "$@"
