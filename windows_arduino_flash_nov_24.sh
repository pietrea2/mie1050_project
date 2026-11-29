#!/usr/bin/env bash
# Compile, upload and open the serial monitor for the Arduino Nano ESP32.
# Works from WSL2 (uses arduino-cli.exe -> COMx ports) and on Linux/Jetson (arduino-cli -> /dev/ttyACMx).
#
# Usage:
#   ./windows_arduino_flash.sh            # auto-detect the port
#   ./windows_arduino_flash.sh COM7       # force a port
#   PORT=COM7 ./windows_arduino_flash.sh  # same, via environment variable

ino_file="firmware/"
FQBN="arduino:esp32:nano_nora"
ARDUINO_VID="0x2341"            # USB vendor ID used by Arduino boards

# Prefer the Windows build in WSL (it can see COM ports), otherwise the Linux one
if command -v arduino-cli.exe >/dev/null 2>&1; then
    CLI="arduino-cli.exe"
elif command -v arduino-cli >/dev/null 2>&1; then
    CLI="arduino-cli"
else
    echo "arduino-cli not found in PATH"; exit 1
fi

# --- Colors (black text on colored background) ---
CYAN_HDR=$'\e[0;30;46m'
OK_GREEN=$'\e[0;30;42m'
FAIL_RED=$'\e[0;30;41m'
RESET=$'\e[0m'

tmp=""
trap 'rm -f "$tmp"; printf "\e[?25h%s\n" "$RESET"' EXIT   # restore cursor + colours, remove temp file

timestamp() {
    date '+%Y-%m-%d %H:%M:%S'
}

# Milliseconds since epoch (GNU date; works in WSL)
now_ms() {
    date +%s%3N
}

format_ms() {
    # $1 = elapsed milliseconds
    local ms="$1"
    local total_s=$((ms / 1000))
    local rem_ms=$((ms % 1000))
    local mins=$((total_s / 60))
    local secs=$((total_s % 60))
    printf "%02d:%02d:%03d" "$mins" "$secs" "$rem_ms"
}

print_header() {
    local title="$1"
    printf "\n%s %s \e[K%s\n" "$CYAN_HDR" "$title" "$RESET"
}

print_ok() {
    local msg="$1"
    local elapsed="$2"
    printf "%s %s [ %s execution time] \e[K%s\n" "$OK_GREEN" "$msg" "$elapsed" "$RESET"
}

print_fail() {
    local msg="$1"
    local code="$2"
    local elapsed="$3"
    printf "%s %s (exit %d) [ %s execution time] \e[K%s\n" "$FAIL_RED" "$msg" "$code" "$elapsed" "$RESET"
}

spinner() {
    local pid="$1"
    local label="$2"
    local frames='|/-\'
    local i=0

    printf '\e[?25l' # hide cursor

    while kill -0 "$pid" 2>/dev/null; do
        i=$(( (i + 1) % 4 ))
        printf "\r%s %c" "$label" "${frames:i:1}"
        sleep 0.1
    done

    printf '\r\e[2K\e[?25h' # clear line + show cursor
}

run_with_spinner_and_output() {
    # Usage: run_with_spinner_and_output "Label..." command args...
    local label="$1"
    shift

    tmp="$(mktemp)"

    "$@" >"$tmp" 2>&1 &
    local pid=$!

    spinner "$pid" "$label"

    wait "$pid"
    local status=$?

    # Always print command output
    cat "$tmp"
    rm -f "$tmp"

    return "$status"
}

# Prints the port of the first connected Nano ESP32 (e.g. COM4 or /dev/ttyACM0), or nothing.
# Matches on the board's FQBN first, then on Arduino's USB vendor ID.
# Handles both the old (list) and new ({"detected_ports": [...]}) JSON formats of arduino-cli.
find_port() {
    "$CLI" board list --format json 2>/dev/null | python3 -c '
import json, sys
fqbn, vid = sys.argv[1], sys.argv[2].lower()
try:
    data = json.load(sys.stdin)
except Exception:
    sys.exit(0)
entries = data.get("detected_ports", []) if isinstance(data, dict) else data
by_fqbn, by_vid = [], []
for e in entries or []:
    port = e.get("port", {})
    if port.get("protocol") != "serial":
        continue
    addr = port.get("address", "")
    boards = e.get("matching_boards") or e.get("boards") or []
    if any(b.get("fqbn") == fqbn for b in boards):
        by_fqbn.append(addr)
    elif str(port.get("properties", {}).get("vid", "")).lower() == vid:
        by_vid.append(addr)
found = by_fqbn + by_vid
if len(found) > 1:
    print("Several boards found: " + ", ".join(found) + " (using the first)", file=sys.stderr)
if found:
    print(found[0])
' "$FQBN" "$ARDUINO_VID"
}

# Waits up to $1 seconds for the board to show up (it disappears briefly while resetting).
wait_for_port() {
    local timeout_s="$1"
    local p
    for ((i = 0; i < timeout_s * 2; i++)); do
        p="$(find_port)"
        if [[ -n "$p" ]]; then echo "$p"; return 0; fi
        sleep 0.5
    done
    return 1
}

resolve_port() {
    # A port given on the command line or in $PORT always wins
    if [[ -n "$PORT_OVERRIDE" ]]; then echo "$PORT_OVERRIDE"; return 0; fi
    wait_for_port "$1"
}

PORT_OVERRIDE="${1:-$PORT}"

# ------------------- FIND BOARD -------------------
print_header "-------- FINDING ARDUINO NANO ESP32 --------"
PORT="$(resolve_port 5)"
if [[ -z "$PORT" ]]; then
    printf "%s No Nano ESP32 found. Connected ports: \e[K%s\n" "$FAIL_RED" "$RESET"
    "$CLI" board list
    echo "Is it plugged in? In WSL, are you using arduino-cli.exe (Windows) rather than the Linux one?"
    echo "You can also pass the port yourself: $0 COM4"
    exit 1
fi
echo "Using port: $PORT"

# ------------------- COMPILE -------------------
print_header "-------- COMPILING FIRMWARE --------"
printf "Start: %s\n" "$(timestamp)"

t0="$(now_ms)"
run_with_spinner_and_output "Compiling..." "$CLI" compile -b "$FQBN" "$ino_file"
compile_status=$?
t1="$(now_ms)"
elapsed="$(format_ms $((t1 - t0)))"

if [[ $compile_status -eq 0 ]]; then
    print_ok "COMPILE SUCCESS" "$elapsed"
else
    print_fail "COMPILE FAILED" "$compile_status" "$elapsed"
    exit "$compile_status"
fi

# ------------------- UPLOAD -------------------
print_header "-------- UPLOADING FIRMWARE --------"
printf "Start: %s\n" "$(timestamp)"

# Check again: the port can change while compiling if the board was replugged
[[ -z "$PORT_OVERRIDE" ]] && PORT="$(resolve_port 5)"
echo "Using port: $PORT"

t0="$(now_ms)"
run_with_spinner_and_output "Uploading..." "$CLI" upload "$ino_file" -p "$PORT" -b "$FQBN"
upload_status=$?
t1="$(now_ms)"
elapsed="$(format_ms $((t1 - t0)))"

if [[ $upload_status -eq 0 ]]; then
    print_ok "UPLOAD SUCCESS" "$elapsed"
else
    print_fail "UPLOAD FAILED" "$upload_status" "$elapsed"
    exit "$upload_status"
fi

# ------------------- MONITOR -------------------
print_header "-------- OPENING SERIAL MONITOR --------"
printf "Start: %s\n" "$(timestamp)"

# The board resets after upload and can come back on a different port, so look for it again
sleep 1
PORT="$(resolve_port 10)"
if [[ -z "$PORT" ]]; then
    printf "%s Board did not come back after upload \e[K%s\n" "$FAIL_RED" "$RESET"
    "$CLI" board list
    exit 1
fi
echo "Using port: $PORT"

t0="$(now_ms)"
"$CLI" monitor -p "$PORT"
monitor_status=$?
t1="$(now_ms)"
elapsed="$(format_ms $((t1 - t0)))"

if [[ $monitor_status -eq 0 ]]; then
    print_ok "MONITOR CLOSED" "$elapsed"
else
    print_fail "MONITOR FAILED" "$monitor_status" "$elapsed"
fi
