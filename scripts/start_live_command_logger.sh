#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_ROOT="$ROOT/results/command_logs"
mkdir -p "$LOG_ROOT"
if [[ -f "$LOG_ROOT/recorder.pid" ]]; then
  REC_PID="$(cat "$LOG_ROOT/recorder.pid")"
  if [[ "$REC_PID" =~ ^[0-9]+$ ]] && kill -0 "$REC_PID" 2>/dev/null && [[ -r "/proc/$REC_PID/cmdline" ]] && tr '\0' ' ' < "/proc/$REC_PID/cmdline" | grep -q 'scripts/live_command_logger.py'; then
    echo "Already recording: PID=$REC_PID"
    echo "View: tail -n 10 -f $LOG_ROOT/latest/live.log"
    exit 0
  fi
fi
source /opt/ros/foxy/setup.bash
source "$ROOT/.deps/unitree_cyclonedds_ws/install/setup.bash"
source "$ROOT/install/setup.bash"
OUT="$LOG_ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
nohup python3 -u "$ROOT/scripts/live_command_logger.py" --output "$OUT" > "$OUT/console.log" 2>&1 < /dev/null &
REC_PID=$!
printf '%s\n' "$REC_PID" > "$LOG_ROOT/recorder.pid"
printf '%s\n' "$REC_PID" > "$OUT/recorder.pid"
ln -sfn "$OUT" "$LOG_ROOT/latest"
sleep 2
if ! kill -0 "$REC_PID" 2>/dev/null; then
  cat "$OUT/console.log"
  exit 1
fi
echo "Recording: PID=$REC_PID"
echo "View: tail -n 10 -f $LOG_ROOT/latest/live.log"
echo "Details: $OUT/events.jsonl"
