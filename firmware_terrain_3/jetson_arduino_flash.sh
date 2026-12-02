#!/bin/bash
#chmod +x jetson_arduino_flash.sh
# ./jetson_arduino_flash.sh

ino_file="firmware/"

# --- Colors (black text on colored background) ---
CYAN_HDR=$'\e[0;30;46m'
OK_GREEN=$'\e[0;30;42m'
FAIL_RED=$'\e[0;30;41m'
RESET=$'\e[0m'

trap 'printf "%s\n" "$RESET"' EXIT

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

    local tmp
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

# ------------------- COMPILE -------------------
print_header "-------- COMPILING FIRMWARE --------"
printf "Start: %s\n" "$(timestamp)"
sleep 2

t0="$(now_ms)"
run_with_spinner_and_output "Compiling..." arduino-cli compile -b arduino:esp32:nano_nora "$ino_file"
compile_status=$?
t1="$(now_ms)"
elapsed="$(format_ms $((t1 - t0)))"

if [[ $compile_status -eq 0 ]]; then
    print_ok "COMPILE SUCCESS" "$elapsed"
else
    print_fail "COMPILE FAILED" "$compile_status" "$elapsed"
fi

# ------------------- UPLOAD -------------------
print_header "-------- UPLOADING FIRMWARE --------"
printf "Start: %s\n" "$(timestamp)"
sleep 2

t0="$(now_ms)"
run_with_spinner_and_output "Uploading..." arduino-cli upload "$ino_file" -p /dev/ttyACM0 -b arduino:esp32:nano_nora
upload_status=$?
t1="$(now_ms)"
elapsed="$(format_ms $((t1 - t0)))"

if [[ $upload_status -eq 0 ]]; then
    print_ok "UPLOAD SUCCESS" "$elapsed"
else
    print_fail "UPLOAD FAILED" "$upload_status" "$elapsed"
fi

# ------------------- MONITOR -------------------
print_header "-------- OPENING SERIAL MONITOR --------"
printf "Start: %s\n" "$(timestamp)"
sleep 2

t0="$(now_ms)"
arduino-cli monitor -p /dev/ttyACM0
monitor_status=$?
t1="$(now_ms)"
elapsed="$(format_ms $((t1 - t0)))"

if [[ $monitor_status -eq 0 ]]; then
    print_ok "MONITOR CLOSED" "$elapsed"
else
    print_fail "MONITOR FAILED" "$monitor_status" "$elapsed"
fi
