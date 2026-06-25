#!/bin/sh
# =============================================================================
# start.sh  —  AGM System Launcher + Background Metrics Collection
#
# CHANGES FROM ORIGINAL:
#   - Added metrics_collect() — runs hogs + pidin + SHM checks in background
#     every 10 seconds, writes to logs/metrics.log
#   - start.sh now runs fully detached (no wait $GP_PID blocking the shell)
#   - Use ./stop.sh to shut everything down cleanly
#   - Ctrl+C in the shell no longer kills AGM processes
#
# STARTUP ORDER:
#   1. watchdog  — must be first so others can register immediately
#   2. compute   — creates SHM, then connects to safety+logger (up to 4s)
#   3. safety    — maps SHM, attaches channel
#   4. logger    — attaches channel
#   5. sensor    — starts sending data (compute must be in MsgReceive first)
#   6. gui       — pure SHM reader, starts last
#   7. metrics   — background stats collector (new)
# =============================================================================

AGM_DIR="/tmp/agm"
LOG_DIR="$AGM_DIR/logs"
PID_FILE="$AGM_DIR/agm.pids"
METRICS_LOG="$LOG_DIR/metrics.log"
METRICS_INTERVAL=10   # seconds between each snapshot

cd "$AGM_DIR" || { echo "ERROR: cannot cd to $AGM_DIR"; exit 1; }
mkdir -p "$LOG_DIR"

echo "=== AGM Startup: $(date) ==="

# ---- Kill stale processes -----------------------------------------------
echo "[startup] Killing stale processes..."
for P in sensor_process compute_process safety_process logger_process watchdog_process gui_process; do
    slay -f "$P" 2>/dev/null
done
# Also kill any stale metrics collector
if [ -f "$PID_FILE" ]; then
    METRICS_PID=$(grep metrics_pid "$PID_FILE" | cut -d= -f2)
    [ -n "$METRICS_PID" ] && kill "$METRICS_PID" 2>/dev/null
fi
sleep 0.5

# ---- Clean stale SHM ----------------------------------------------------
rm -f /dev/shmem/agm_params /dev/shmem/agm_log
echo "[startup] SHM cleaned"

# ---- Start watchdog first -----------------------------------------------
echo "[startup] Starting watchdog_process..."
./watchdog_process > "$LOG_DIR/watchdog.log" 2>&1 &
WD_PID=$!
sleep 0.5

# ---- Start compute -------------------------------------------------------
echo "[startup] Starting compute_process..."
./compute_process > "$LOG_DIR/compute.log" 2>&1 &
CP_PID=$!
sleep 0.5

# ---- Start safety and logger --------------------------------------------
echo "[startup] Starting safety_process..."
./safety_process > "$LOG_DIR/safety.log" 2>&1 &
SF_PID=$!
sleep 0.3

echo "[startup] Starting logger_process..."
./logger_process > "$LOG_DIR/logger.log" 2>&1 &
LG_PID=$!

# ---- Wait for compute to finish connecting ------------------------------
echo "[startup] Waiting 5s for compute to connect to safety and logger..."
sleep 5

# ---- Start sensor -------------------------------------------------------
echo "[startup] Starting sensor_process..."
./sensor_process > "$LOG_DIR/sensor.log" 2>&1 &
SP_PID=$!
sleep 1

# ---- Start GUI ----------------------------------------------------------
echo "[startup] Starting gui_process..."
./gui_process > "$LOG_DIR/gui.log" 2>&1 &
GP_PID=$!
sleep 2

# ---- Start background metrics collector ---------------------------------
# Runs every METRICS_INTERVAL seconds, writes snapshot to metrics.log
# Does NOT block the shell. Safe against Ctrl+C.
metrics_collect() {
    SNAP=0
    echo "=== AGM Metrics Collector started: $(date) ===" > "$METRICS_LOG"
    echo "    Interval: ${METRICS_INTERVAL}s" >> "$METRICS_LOG"
    echo "    PIDs: watchdog=$WD_PID compute=$CP_PID safety=$SF_PID logger=$LG_PID sensor=$SP_PID gui=$GP_PID" >> "$METRICS_LOG"

    while true; do
        SNAP=$((SNAP + 1))
        TIMESTAMP=$(date "+%H:%M:%S")

        {
            echo ""
            echo "========================================================"
            echo "  SNAPSHOT #${SNAP}   time=${TIMESTAMP}"
            echo "========================================================"

            echo ""
            echo "--- PROCESS STATES (pidin) ---"
            pidin | grep -E "sensor_process|compute_process|safety_process|logger_process|watchdog_process|gui_process"

            echo ""
            echo "--- CPU USAGE (hogs, 1 sample) ---"
            hogs -i 2 -n 2 2>/dev/null | tail -n +2 | grep -E "sensor_process|compute_process|safety_process|logger_process|watchdog_process|gui_process"


            echo ""
            echo "--- MEMORY USAGE (pidin mem) ---"
            pidin mem 2>/dev/null | grep -E "sensor_process|compute_process|safety_process|logger_process|watchdog_process|gui_process"

            echo ""
            echo "--- SHARED MEMORY ---"
            ls -lh /dev/shmem/agm_* 2>/dev/null || echo "  WARNING: SHM not found"

            echo ""
            echo "--- IPC CHANNELS (sin channel) ---"
            sin channel 2>/dev/null | grep -E "sensor_process|compute_process|safety_process|logger_process|watchdog_process|gui_process"

            echo ""
            echo "--- LAST 3 LINES: compute.log ---"
            tail -3 "$LOG_DIR/compute.log" 2>/dev/null

            echo ""
            echo "--- LAST 3 LINES: safety.log ---"
            tail -3 "$LOG_DIR/safety.log" 2>/dev/null

            echo ""
            echo "--- LAST 3 LINES: watchdog.log ---"
            tail -3 "$LOG_DIR/watchdog.log" 2>/dev/null

        } >> "$METRICS_LOG" 2>&1

        sleep "$METRICS_INTERVAL"

        # Stop collecting if all AGM processes are gone
        if ! pidin | grep -q "compute_process"; then
            echo "[metrics] compute_process gone — stopping collector" >> "$METRICS_LOG"
            break
        fi
    done
}

# Launch metrics collector as background subshell
(metrics_collect) &
MT_PID=$!

# ---- Save all PIDs to file for stop.sh ----------------------------------
{
    echo "watchdog_pid=$WD_PID"
    echo "compute_pid=$CP_PID"
    echo "safety_pid=$SF_PID"
    echo "logger_pid=$LG_PID"
    echo "sensor_pid=$SP_PID"
    echo "gui_pid=$GP_PID"
    echo "metrics_pid=$MT_PID"
} > "$PID_FILE"

echo ""
echo "=== All processes started ==="
printf "  %-20s PID %d\n" "watchdog_process"  $WD_PID
printf "  %-20s PID %d\n" "compute_process"   $CP_PID
printf "  %-20s PID %d\n" "safety_process"    $SF_PID
printf "  %-20s PID %d\n" "logger_process"    $LG_PID
printf "  %-20s PID %d\n" "sensor_process"    $SP_PID
printf "  %-20s PID %d\n" "gui_process"       $GP_PID
printf "  %-20s PID %d\n" "metrics_collector" $MT_PID
echo ""
echo "Logs:    $LOG_DIR/"
echo "Metrics: $METRICS_LOG  (updated every ${METRICS_INTERVAL}s)"
echo "PIDs:    $PID_FILE"
echo ""
echo "To view live metrics:   tail -f $METRICS_LOG"
echo "To stop everything:     sh $AGM_DIR/stop.sh"
echo "To check processes:     pidin | grep -E 'watchdog|compute|safety|logger|sensor|gui'"
echo ""
echo "start.sh complete — shell is FREE (no Ctrl+C needed)"

# ---- Shell is returned to user immediately ------------------------------
# All processes run detached. Use stop.sh to shut down.
exit 0
