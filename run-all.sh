#!/usr/bin/env bash
# Start all seven simulations together against the real PLC (one common OPC UA server, port 4840).
#
#   ./run-all.sh                 real PLC: all seven simulators + their Godot views (each sim's  run.sh --no-mock)
#   ./run-all.sh --tile          ... and arrange the seven Godot windows in a 4 x 2 grid on the screen
#   ./run-all.sh --only level,robot        only these (ballplate valve transport level intersection jacket robot)
#   ./run-all.sh --mock          every sim with its own mock PLC instead (demo without a PLC)
#   ./run-all.sh --no-godot      headless (simulators only)
#   ./run-all.sh --godot /path/to/Godot_v4.3-stable_linux.x86_64
#
# The first simulation starts the common OPC UA server (plc-hub); it stops 30 s after the last simulation has ended.
# Closing the Godot window of one simulation stops only that simulation; Ctrl+C here stops them all.
# Logs: ./logs/run-all-<sim>.log (and each simulation's own logs/ folder).  Environment: VENV, GODOT as in the sims' run.sh.

set -u
cd "$(dirname "$(readlink -f "$0")")"
ALL=(ballplate valve transport level intersection jacket robot)
SEL=("${ALL[@]}"); MODE=(--no-mock); TILE=0; PASS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --mock)     MODE=(); shift ;;
        --tile)     TILE=1; shift ;;
        --no-godot) PASS+=(--no-godot); shift ;;
        --godot)    PASS+=(--godot "${2:?--godot needs a path}"); shift 2 ;;
        --only)     IFS=, read -r -a SEL <<< "${2:?--only needs a comma separated list}"; shift 2 ;;
        -h|--help)  sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option: $1 (try --help)"; exit 2 ;;
    esac
done
for s in "${SEL[@]}"; do [ -x "$s-sim/run.sh" ] || { echo "unknown simulation: $s (one of: ${ALL[*]})"; exit 2; }; done

SW=1920; SH=1080
if command -v xrandr >/dev/null 2>&1; then
    R=$(xrandr --current 2>/dev/null | awk '/\*/ {print $1; exit}')
    [ -n "$R" ] && { SW=${R%x*}; SH=${R#*x}; }
fi
COLS=4; ROWS=2
WW=$((SW / COLS)); WH=$((SH / ROWS))

mkdir -p logs
PIDS=()
cleanup() {
    trap - EXIT INT TERM
    echo; echo ">> stopping all simulations"
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    wait 2>/dev/null
}
trap cleanup EXIT INT TERM

PORT=$(python3 -c 'import tomllib; print(tomllib.load(open("plc-hub/config/hub.toml","rb")).get("hub",{}).get("port",4840))' 2>/dev/null || echo 4840)
i=0
for s in "${SEL[@]}"; do
    GA=""
    [ "$TILE" = 1 ] && GA="--windowed --resolution ${WW}x$((WH - 50)) --position $(( (i % COLS) * WW )),$(( (i / COLS) * WH + 30 ))"
    echo ">> starting $s-sim (log: logs/run-all-$s.log)"
    GODOT_ARGS="$GA" "$s-sim/run.sh" "${MODE[@]}" "${PASS[@]}" > "logs/run-all-$s.log" 2>&1 &
    PIDS+=("$!")
    i=$((i + 1))
    sleep 2                      # the first one starts the common server; the others find it running
done
echo
echo ">> all started.  The real PLC connects to opc.tcp://$(hostname -I 2>/dev/null | awk '{print $1}'):$PORT  (all tags in ns=2, one connection is enough)"
echo ">> Ctrl+C stops everything; closing one Godot window stops only that simulation."
wait
