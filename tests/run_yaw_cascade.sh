#!/usr/bin/env bash
# Linux/WSL offline checks. Link the robot entry point, never run it.
set -euo pipefail
cd "$(dirname "$0")/.."
out=build/cascade_checks
flags=(-std=c++23 -pthread -DCONFIG_INFANTRY_TUNNEL=1 -I3rdparty/include -Iinclude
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
"${CXX:-g++}" "${flags[@]}" src/main.cc "${objects[@]}" -o "$out/infantry_tunnel_link_only"
echo 'infantry_tunnel linked (not executed)'
"${CXX:-g++}" "${flags[@]}" tests/infantry_tunnel_euler_test.cc "${objects[@]}" -lutil -o "$out/infantry_tunnel_euler"
"$out/infantry_tunnel_euler"
for t in yaw_cascade yaw_simple infantry_tunnel_yaw yaw_sweep yaw_fine yaw_local wheel_bench infantry_tunnel_safety; do
    "${CXX:-g++}" "${flags[@]}" "tests/${t}_test.cc" -o "$out/$t"
    "$out/$t"
    echo "$t passed"
done
"${CXX:-g++}" "${flags[@]}" tests/yaw_cascade_can_test.cc "${mock_objects[@]}" -o "$out/mit_can"
"$out/mit_can"
echo 'MIT CAN and Scope passed'
"${CXX:-g++}" "${flags[@]}" tests/infantry_tunnel_shoot_test.cc "${mock_objects[@]}" "$out/src/io/scope_server.cc.o" -o "$out/infantry_tunnel_shoot"
"$out/infantry_tunnel_shoot"
python3 - <<'PY'
import csv
from pathlib import Path
import re

source = Path('src/gimbal/gimbal_temp.cc').read_text(encoding='utf-8')
header = source.split('infantry_tunnel_csv << "t_s,event,', 1)[1].split('last_lock_reason', 1)[0]
fields = ('t_s,event,' + re.sub(r'["\s]', '', header) + 'last_lock_reason').split(',')
with open('build/cascade_checks/feedback_test.csv', encoding='utf-8', newline='') as f:
    rows = list(csv.reader(f))
assert len(rows) == 6 and all(len(row) == len(fields) for row in rows)
assert len(fields)==len(set(fields))
assert all(float(dict(zip(fields,row))['lock_count']) == 0 for row in rows)
step = dict(zip(fields, rows[2]))
assert float(step['yc_goal_deg']) == -179 and float(step['yaw_error_deg']) == 2
assert float(step['yc_active']) == 1 and float(step['yaw_tff_nm']) > 0
assert float(step['yaw_tau_limit']) == 10 and float(step['yaw_max_torque_nm']) == 10
expected_rate = 2 * (8 + .2 * .001)
assert abs(float(step['yc_rate_error_deg_s']) - expected_rate) < .001
assert abs(float(step['yaw_target_rate_deg_s']) - expected_rate) < .001
assert float(step['yc_simple']) == 1 and float(step['yaw_accel_deg_s2']) == 0
assert float(step['yaw_rel_trip_deg_s']) == float(step['yaw_rel_base_deg_s']) == 0
assert float(step['yaw_over_ms']) == 0
assert all(float(step[k]) == 0 for k in ('yc_osc_center_deg','yc_osc_ff_deg_s','yc_rel_limited','yc_osc_amp','yc_osc_period'))
assert float(step['yc_continuous']) == 1
assert float(step['yaw_release_brake']) == 0 and float(step['follow_w_mps']) == 0
assert float(step['yc_output_limit_nm'])==10 and float(step['yc_torque_scale'])==1
assert float(step['yc_follow_scale'])==1 and float(step['yc_reverse_brake'])==0
assert float(step['head_pos_ki']) == 10 and float(step['pitch_i_deg_s']) == 0
for prefix, expected in [('yaw_angle', [8.0,.2,.2]), ('yaw_rate', [2.0,.6,.008]), ('follow', [2,0,10])]:
    assert [float(step[prefix+'_k'+term]) for term in 'pid'] == expected
print('Cascade CSV header, units and values passed')
PY
