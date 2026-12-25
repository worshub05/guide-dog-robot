#!/bin/bash
# Day 12: walk the dog repeatedly with different balance gains and tabulate the result.
#
# Run the simulator and the odometry node FIRST, in their own terminals:
#     bash ~/robodog_ws/simstart.sh
#     ros2 run robo_dog odom
# then run this. It starts and stops the walk node itself, once per gain set, and leaves the
# simulator alone. Each run is measured against the heading the dog had when that run began, so the
# dog simply carries on across the empty world between runs.
#
#     bash scripts/tune_balance.sh            # the default sweep
#     DURATION=20 bash scripts/tune_balance.sh
set -u
CSV=${CSV:-/tmp/tune_balance.csv}
DURATION=${DURATION:-25}
SPEED=${SPEED:-0.08}
rm -f "$CSV"

# label           balance heading kp_att kd_att kp_yaw
RUNS=(
  "openloop         false   false   0.0    0.00   0.0"
  "att_only         true    false   0.8    0.08   0.0"
  "baseline         true    true    0.8    0.08   1.2"
  "kp_low           true    true    0.4    0.08   1.2"
  "kp_high          true    true    1.6    0.08   1.2"
  "kd_zero          true    true    0.8    0.00   1.2"
  "kd_high          true    true    0.8    0.25   1.2"
  "yaw_high         true    true    0.8    0.08   2.4"
)

for run in "${RUNS[@]}"; do
  read -r label bal head kp kd kpy <<< "$run"
  echo
  echo "=============================================================="
  echo " $label   balance=$bal heading=$head kp_att=$kp kd_att=$kd kp_yaw=$kpy"
  echo "=============================================================="

  pkill -f "lib/robo_dog/walk" 2>/dev/null; sleep 2
  ros2 run robo_dog walk --ros-args \
      -p balance:=$bal -p heading_hold:=$head \
      -p kp_att:=$kp -p kd_att:=$kd -p kp_yaw:=$kpy >/dev/null 2>&1 &
  sleep 8                                   # let it stand up (2.5 s of sim time)

  ros2 run robo_dog metrics --ros-args \
      -p label:="$label" -p duration:=$DURATION.0 -p csv:="$CSV" 2>&1 \
      | grep -E "===|[a-z_]+_(deg|m|dps|mps|s)|samples|recording started" &
  METRICS=$!
  sleep 2

  # publish for longer than the recording window so the dog is still walking when it ends
  timeout $((DURATION * 2)) ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: $SPEED}}" >/dev/null 2>&1 &
  PUB=$!
  wait $METRICS
  kill $PUB 2>/dev/null
  pkill -f "lib/robo_dog/walk" 2>/dev/null
  sleep 2
done

echo
echo "=============================== SUMMARY ==============================="
python3 - "$CSV" <<'PYEOF'
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
cols = ['label', 'roll_rms_deg', 'roll_peak_deg', 'pitch_rms_deg', 'gyro_rms_dps',
        'lateral_rms_m', 'lateral_peak_m', 'heading_err_deg', 'distance_m', 'speed_mps']
def nice(c):
    for a, b in (('_rms_deg', ' rms(deg)'), ('_peak_deg', ' peak(deg)'), ('_err_deg', ' err(deg)'),
                 ('_rms_dps', ' rms(deg/s)'), ('_rms_m', ' rms(m)'), ('_peak_m', ' peak(m)'),
                 ('_mps', '(m/s)'), ('_m', '(m)')):
        if c.endswith(a):
            return c[:-len(a)] + b
    return c
head = ['label'] + [nice(c) for c in cols[1:]]
w = [max(len(h), 12) for h in head]
print('  '.join(h.rjust(x) if i else h.ljust(x) for i, (h, x) in enumerate(zip(head, w))))
for r in rows:
    cells = [r['label'].ljust(w[0])]
    cells += [f'{float(r[c]):.3f}'.rjust(x) for c, x in zip(cols[1:], w[1:])]
    print('  '.join(cells))
print()
print("Lower is better for every column except distance and speed.")
print("roll/pitch rms says how level it stayed; lateral rms says whether it walked straight;")
print("heading err says where it ended up pointing. Pick the gains that cut tilt and sideways")
print("deviation without costing distance.")
PYEOF
echo "Raw rows: $CSV"
