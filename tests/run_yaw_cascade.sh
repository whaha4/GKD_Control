#!/usr/bin/env bash
# Linux/WSL offline checks. Link the robot entry point, never run it.
set -euo pipefail
cd "$(dirname "$0")/.."
out=build/cascade_checks
flags=(-std=c++23 -pthread -DCONFIG_BUBIN=1 -I3rdparty/include -Iinclude
       -Iinclude/{chassis,configs,control,device,device/referee,gimbal,io,logger,robot_controller,shoot,utils})
mapfile -t sources < <(find src -name '*.cc' ! -path src/main.cc)
sources+=(3rdparty/src-serial/src/{serial.cc,impl/unix.cc,impl/list_ports/list_ports_linux.cc})
objects=()
mock_objects=()
for file in "${sources[@]}"; do
    obj="$out/$file.o"
    mkdir -p "$(dirname "$obj")"
    objects+=("$obj")
    # The fixture supplies its own CAN.
    case "$file" in
        src/io/can.cc) ;;
        *) mock_objects+=("$obj") ;;
    esac
done
printf '%s\n' "${sources[@]}" | xargs -P "${JOBS:-4}" -I@ "${CXX:-g++}" "${flags[@]}" -c @ -o "$out/@.o"
"${CXX:-g++}" "${flags[@]}" src/main.cc "${objects[@]}" -o "$out/bubin_link_only"
echo 'bubin linked (not executed)'
for t in yaw_cascade yaw_simple bubin_yaw trigger_jam bubin_safety; do
    "${CXX:-g++}" "${flags[@]}" "tests/${t}_test.cc" -o "$out/$t"
    "$out/$t"
    echo "$t passed"
done
"${CXX:-g++}" "${flags[@]}" tests/yaw_cascade_can_test.cc "${mock_objects[@]}" -o "$out/mit_can"
"$out/mit_can"
echo 'MIT CAN passed'
for t in bubin_pitch bubin_auto_aim; do
    "${CXX:-g++}" "${flags[@]}" "tests/${t}_test.cc" "${objects[@]}" -o "$out/$t"
    "$out/$t"
    echo "$t passed"
done
