#!/bin/bash
# Day 12 round three. The ordering is the fix: get the dog WALKING first, then measure it.
# Round two started the metrics node before the command, so it could latch onto the stand-up
# transient and then record 25 s of a stationary dog. Here nothing is measured until the dog has
# been walking for several seconds, and a run that still fails is retried once.
set -u
CSV=${CSV:-/tmp/tune_round3.csv}
DURATION=${DURATION:-25}
SPEED=${SPEED:-0.08}
rm -f "$CSV" /tmp/walk_*.log

# label             kp_att kd_att kp_yaw
RUNS=(
  "baseline           0.8    0.08   1.2"
  "kd_high            0.8    0.25   1.2"
  "yaw_high           0.8    0.08   2.4"
  "kd_yaw_both        0.8    0.25   2.4"
  "kp_high            1.6    0.08   1.2"
  "best_guess         0.8    0.25   2.4"
)

one_run() {
  local label=$1 kp=$2 kd=$3 kpy=$4
  pkill -f "lib/robo_dog/walk" 2>/dev/null; sleep 3
  ros2 run robo_dog walk --ros-args \
      -p kp_att:=$kp -p kd_att:=$kd -p kp_yaw:=$kpy > /tmp/walk_$label.log 2>&1 &
  sleep 10                                           # stand up

  timeout $((DURATION * 3)) ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: $SPEED}}" >/dev/null 2>&1 &
  local PUB=$!
  sleep 8                                            # let it get properly walking FIRST

  ros2 run robo_dog metrics --ros-args \
      -p label:="$label" -p duration:=$DURATION.0 -p csv:="$CSV" -p start_speed:=0.03 2>&1 \
      | grep -E "===|[a-z_]+_(deg|m|dps|mps|s)|samples|recording started|Not enough|clock"
  kill $PUB 2>/dev/null
  pkill -f "lib/robo_dog/walk" 2>/dev/null
  sleep 2
  if grep -qiE "unreachable|traceback|error" /tmp/walk_$label.log; then
    echo "  >>> walk node reported:"
    grep -iE "unreachable|traceback|error" /tmp/walk_$label.log | head -3 | sed 's/^/      /'
  fi
  tail -1 "$CSV" 2>/dev/null | grep -q "^$label," && \
    awk -F, -v l="$label" '$1==l {exit ($10 < 0.5)}' "$CSV"
}

for run in "${RUNS[@]}"; do
  read -r label kp kd kpy <<< "$run"
  echo; echo "=============================================================="
  echo " $label   kp_att=$kp kd_att=$kd kp_yaw=$kpy"
  echo "=============================================================="
  if ! one_run "$label" "$kp" "$kd" "$kpy"; then
    echo "  >>> that run did not move; retrying once"
    grep -v "^$label," "$CSV" > "$CSV.tmp" 2>/dev/null && mv "$CSV.tmp" "$CSV"
    one_run "$label" "$kp" "$kd" "$kpy" || echo "  >>> failed twice; see /tmp/walk_$label.log"
  fi
done

echo; echo "=============================== SUMMARY ==============================="
python3 - "$CSV" <<'PYEOF'
import csv, statistics, sys
rows = [r for r in csv.DictReader(open(sys.argv[1]))]
valid = [r for r in rows if float(r['distance_m']) >= 0.5]
cols = ['roll_rms_deg', 'roll_peak_deg', 'pitch_rms_deg', 'gyro_rms_dps',
        'lateral_rms_m', 'heading_err_deg', 'distance_m']
def nice(c):
    for a, b in (('_rms_deg', ' rms(deg)'), ('_peak_deg', ' peak(deg)'), ('_err_deg', ' err(deg)'),
                 ('_rms_dps', ' rms(deg/s)'), ('_rms_m', ' rms(m)'), ('_m', '(m)')):
        if c.endswith(a):
            return c[:-len(a)] + b
    return c
head = ['label'] + [nice(c) for c in cols]
w = [max(len(h), 13) for h in head]
print('  '.join(h.rjust(x) if i else h.ljust(x) for i, (h, x) in enumerate(zip(head, w))))
for r in rows:
    flag = '' if float(r['distance_m']) >= 0.5 else '  INVALID: barely moved'
    print('  '.join([r['label'].ljust(w[0])] +
                    [f'{float(r[c]):.3f}'.rjust(x) for c, x in zip(cols, w[1:])]) + flag)
print(f'\n{len(valid)} of {len(rows)} runs valid.')
print('From Day 12 round two, the repeatable noise floor on two good baselines was:')
print('  roll rms 0.07 deg, lateral rms 0.001 m, distance 0.011 m, heading err 1.17 deg.')
print('A difference smaller than that is not a difference.')
PYEOF
echo "Raw: $CSV   Logs: /tmp/walk_*.log"
