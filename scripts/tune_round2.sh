#!/bin/bash
# Day 12 round two. Three fixes over tune_balance.sh:
#   1. the walk node's output is KEPT, in /tmp/walk_<label>.log, so a failed run can be explained
#   2. baseline is repeated three times to measure run-to-run variation (the noise floor), without
#      which any difference smaller than that floor is unreadable
#   3. a run that barely moves is reported as INVALID rather than quietly tabulated
#
# Simulator and odom in their own terminals first, as before.
set -u
CSV=${CSV:-/tmp/tune_round2.csv}
DURATION=${DURATION:-25}
SPEED=${SPEED:-0.08}
rm -f "$CSV" /tmp/walk_*.log

# label             balance heading kp_att kd_att kp_yaw
RUNS=(
  "baseline_a         true    true    0.8    0.08   1.2"
  "baseline_b         true    true    0.8    0.08   1.2"
  "baseline_c         true    true    0.8    0.08   1.2"
  "kp_low             true    true    0.4    0.08   1.2"
  "kp_high            true    true    1.6    0.08   1.2"
  "kd_high_yaw_high   true    true    0.8    0.25   2.4"
)

for run in "${RUNS[@]}"; do
  read -r label bal head kp kd kpy <<< "$run"
  echo
  echo "=============================================================="
  echo " $label   kp_att=$kp kd_att=$kd kp_yaw=$kpy"
  echo "=============================================================="

  pkill -f "lib/robo_dog/walk" 2>/dev/null; sleep 2
  ros2 run robo_dog walk --ros-args \
      -p balance:=$bal -p heading_hold:=$head \
      -p kp_att:=$kp -p kd_att:=$kd -p kp_yaw:=$kpy > /tmp/walk_$label.log 2>&1 &
  sleep 10                                  # let it stand up before anything is measured

  ros2 run robo_dog metrics --ros-args \
      -p label:="$label" -p duration:=$DURATION.0 -p csv:="$CSV" -p start_speed:=0.03 2>&1 \
      | grep -E "===|[a-z_]+_(deg|m|dps|mps|s)|samples|recording started|Not enough" &
  METRICS=$!
  sleep 2

  timeout $((DURATION * 3)) ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: $SPEED}}" >/dev/null 2>&1 &
  PUB=$!
  wait $METRICS
  kill $PUB 2>/dev/null
  pkill -f "lib/robo_dog/walk" 2>/dev/null

  # did the walk node complain? this is what round one threw away
  if grep -qiE "unreachable|traceback|error" /tmp/walk_$label.log; then
    echo "  >>> the walk node reported a problem:"
    grep -iE "unreachable|traceback|error" /tmp/walk_$label.log | head -3 | sed 's/^/      /'
  fi
  sleep 2
done

echo
echo "=============================== SUMMARY ==============================="
python3 - "$CSV" <<'PYEOF'
import csv, statistics, sys
rows = list(csv.DictReader(open(sys.argv[1])))
cols = ['label', 'roll_rms_deg', 'roll_peak_deg', 'pitch_rms_deg', 'gyro_rms_dps',
        'lateral_rms_m', 'heading_err_deg', 'distance_m']
def nice(c):
    for a, b in (('_rms_deg', ' rms(deg)'), ('_peak_deg', ' peak(deg)'), ('_err_deg', ' err(deg)'),
                 ('_rms_dps', ' rms(deg/s)'), ('_rms_m', ' rms(m)'), ('_m', '(m)')):
        if c.endswith(a):
            return c[:-len(a)] + b
    return c
head = ['label'] + [nice(c) for c in cols[1:]]
w = [max(len(h), 13) for h in head]
print('  '.join(h.rjust(x) if i else h.ljust(x) for i, (h, x) in enumerate(zip(head, w))))
for r in rows:
    flag = '  INVALID: barely moved' if float(r['distance_m']) < 0.5 else ''
    cells = [r['label'].ljust(w[0])]
    cells += [f'{float(r[c]):.3f}'.rjust(x) for c, x in zip(cols[1:], w[1:])]
    print('  '.join(cells) + flag)

base = [r for r in rows if r['label'].startswith('baseline')]
if len(base) >= 2:
    print('\n--- run-to-run variation, from the repeated baseline ---')
    for c in cols[1:]:
        vals = [float(r[c]) for r in base]
        sd = statistics.stdev(vals)
        print(f'  {nice(c):<20} mean {statistics.mean(vals):7.3f}   sd {sd:6.3f}   '
              f'spread {max(vals) - min(vals):6.3f}')
    print('\n  A difference between two gain sets is only real if it is bigger than this spread.')
PYEOF
echo "Raw rows: $CSV   Walk logs: /tmp/walk_*.log"
