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
    # The fixture supplies its own CAN and includes scope_server.cc directly.
    case "$file" in
        src/io/can.cc|src/io/scope_server.cc) ;;
        *) mock_objects+=("$obj") ;;
    esac
done
printf '%s\n' "${sources[@]}" | xargs -P "${JOBS:-4}" -I@ "${CXX:-g++}" "${flags[@]}" -c @ -o "$out/@.o"
"${CXX:-g++}" "${flags[@]}" src/main.cc "${objects[@]}" -o "$out/bubin_link_only"
echo 'bubin linked (not executed)'
for t in yaw_cascade bubin_yaw yaw_sweep yaw_fine yaw_local wheel_bench bubin_safety; do
    "${CXX:-g++}" "${flags[@]}" "tests/${t}_test.cc" -o "$out/$t"
    "$out/$t"
    echo "$t passed"
done
"${CXX:-g++}" "${flags[@]}" tests/yaw_cascade_can_test.cc "${mock_objects[@]}" -o "$out/mit_can"
"$out/mit_can"
echo 'MIT CAN and Scope passed'
python3 - <<'PY'
import csv
from pathlib import Path
import re

source = Path('src/gimbal/gimbal_temp.cc').read_text(encoding='utf-8')
header = source.split('bubin_csv << "t_s,event,', 1)[1].split('last_lock_reason', 1)[0]
fields = ('t_s,event,' + re.sub(r'["\s]', '', header) + 'last_lock_reason').split(',')
with open('build/cascade_checks/feedback_test.csv', encoding='utf-8', newline='') as f:
    rows = list(csv.reader(f))
assert len(rows) == 6 and all(len(row) == len(fields) for row in rows)
step = dict(zip(fields, rows[3]))
assert float(step['yc_goal_deg']) == -179 and float(step['yaw_error_deg']) == 2
assert float(step['yc_active']) == 1 and float(step['yaw_tff_nm']) > 0
assert abs(float(step['yc_rate_error_deg_s']) - 1.75) < .001
assert float(step['yaw_rel_trip_deg_s']) == 220 and float(step['yaw_over_ms']) == 0
assert float(step['yaw_release_brake']) == 0 and float(step['follow_w_mps']) == 0
print('Cascade CSV header, units and values passed')
PY
