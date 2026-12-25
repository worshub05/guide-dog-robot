#!/bin/bash
# Day 12, final round: fewer configurations, real repeats.
# Rounds one to three compared many gain sets with one run each, which cannot separate a real
# difference from run-to-run scatter. Three configurations x three repeats can.
#   control  the Day 11 guesses
#   candA    kd 0.25 and yaw 2.4 (best all-rounder so far)
#   candB    candA plus kp 1.6 (best tilt and heading seen, but on one run only)
set -u
CSV=${CSV:-/tmp/tune_final.csv}
DURATION=${DURATION:-25}
SPEED=${SPEED:-0.08}
REPEATS=${REPEATS:-3}
rm -f "$CSV" /tmp/walk_*.log

# name     kp_att kd_att kp_yaw
CONFIGS=(
  "control   0.8    0.08   1.2"
  "candA     0.8    0.25   2.4"
  "candB     1.6    0.25   2.4"
)

one_run() {
  local label=$1 kp=$2 kd=$3 kpy=$4
  pkill -f "lib/robo_dog/walk" 2>/dev/null; sleep 3
  ros2 run robo_dog walk --ros-args \
      -p kp_att:=$kp -p kd_att:=$kd -p kp_yaw:=$kpy > /tmp/walk_$label.log 2>&1 &
  sleep 10
  timeout $((DURATION * 3)) ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: $SPEED}}" >/dev/null 2>&1 &
  local PUB=$!
  sleep 8                                            # walking before anything is measured
  ros2 run robo_dog metrics --ros-args \
      -p label:="$label" -p duration:=$DURATION.0 -p csv:="$CSV" -p start_speed:=0.03 2>&1 \
      | grep -E "recording started|Not enough|clock jumped"
  kill $PUB 2>/dev/null
  pkill -f "lib/robo_dog/walk" 2>/dev/null
  sleep 2
  # a real problem only: the wait-set error is just rclpy being torn down by pkill
  grep -iE "unreachable|Error" /tmp/walk_$label.log | grep -v "wait set" | head -2 | sed 's/^/      /'
  awk -F, -v l="$label" '$1==l {exit ($10 < 0.5)}' "$CSV" 2>/dev/null
}

for cfg in "${CONFIGS[@]}"; do
  read -r name kp kd kpy <<< "$cfg"
  for i in $(seq 1 $REPEATS); do
    echo; echo "--- $name run $i of $REPEATS   kp_att=$kp kd_att=$kd kp_yaw=$kpy ---"
    one_run "${name}_$i" "$kp" "$kd" "$kpy" || {
      echo "  >>> did not move, retrying once"
      grep -v "^${name}_$i," "$CSV" > "$CSV.t" 2>/dev/null && mv "$CSV.t" "$CSV"
      one_run "${name}_$i" "$kp" "$kd" "$kpy" || echo "  >>> failed twice"
    }
  done
done

echo; echo "=============================== RESULT ==============================="
python3 - "$CSV" <<'PYEOF'
import csv, statistics, sys
rows = [r for r in csv.DictReader(open(sys.argv[1])) if float(r['distance_m']) >= 0.5]
cols = [('roll_rms_deg', 'roll rms(deg)'), ('roll_peak_deg', 'roll peak(deg)'),
        ('pitch_rms_deg', 'pitch rms(deg)'), ('lateral_rms_m', 'lateral rms(m)'),
        ('heading_err_deg', 'heading err(deg)'), ('distance_m', 'distance(m)')]
groups = {}
for r in rows:
    groups.setdefault(r['label'].rsplit('_', 1)[0], []).append(r)

print(f'{"config":<10}{"n":>3}  ' + '  '.join(f'{n:>22}' for _, n in cols))
for name, rs in groups.items():
    cells = []
    for key, _ in cols:
        v = [float(r[key]) for r in rs]
        m = statistics.mean(v)
        sd = statistics.stdev(v) if len(v) > 1 else 0.0
        cells.append(f'{m:9.3f} +/- {sd:<8.3f}')
    print(f'{name:<10}{len(rs):>3}  ' + '  '.join(cells))

print('\nA difference between two configs is real only if the gap between their means is larger')
print('than their spreads. With n=3 that is a rough test, not a significance test, but it is')
print('enough to stop reading noise as signal.')
ctrl = groups.get('control')
if ctrl and len(groups) > 1:
    print('\nAgainst control:')
    for name, rs in groups.items():
        if name == 'control':
            continue
        bits = []
        for key, label in cols:
            a = statistics.mean([float(r[key]) for r in ctrl])
            b = statistics.mean([float(r[key]) for r in rs])
            sd = max(statistics.stdev([float(r[key]) for r in ctrl]) if len(ctrl) > 1 else 0,
                     statistics.stdev([float(r[key]) for r in rs]) if len(rs) > 1 else 0)
            verdict = 'real' if abs(b - a) > 2 * sd and sd > 0 else 'noise'
            arrow = 'better' if (b < a) != (key == 'distance_m') else 'worse'
            bits.append(f'    {label:<18} {a:7.3f} -> {b:7.3f}  {arrow:<6} ({verdict})')
        print(f'  {name}:')
        print('\n'.join(bits))
PYEOF
echo "Raw: $CSV"
