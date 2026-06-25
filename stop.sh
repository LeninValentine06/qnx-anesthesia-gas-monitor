#!/bin/sh
# =============================================================================
# stop.sh  —  AGM System Shutdown
# Reads PIDs from agm.pids and kills all processes cleanly.
# =============================================================================

AGM_DIR="/tmp/agm"
PID_FILE="$AGM_DIR/agm.pids"
LOG_DIR="$AGM_DIR/logs"

echo "=== AGM Shutdown: $(date) ==="

# ---- Read PIDs from file -------------------------------------------------
if [ -f "$PID_FILE" ]; then
    . "$PID_FILE"   # sources the file, sets all _pid variables
    echo "[stop] Read PIDs from $PID_FILE"
else
    echo "[stop] WARNING: $PID_FILE not found — using slay fallback"
fi

# ---- Kill metrics collector first (non-critical) -------------------------
if [ -n "$metrics_pid" ]; then
    echo "[stop] Stopping metrics_collector (PID $metrics_pid)..."
    kill "$metrics_pid" 2>/dev/null
fi

# ---- Kill AGM processes in reverse startup order -------------------------
for NAME_PID in \
    "gui_process:$gui_pid" \
    "sensor_process:$sensor_pid" \
    "logger_process:$logger_pid" \
    "safety_process:$safety_pid" \
    "compute_process:$compute_pid" \
    "watchdog_process:$watchdog_pid"
do
    NAME=$(echo "$NAME_PID" | cut -d: -f1)
    PID=$(echo  "$NAME_PID" | cut -d: -f2)
    if [ -n "$PID" ]; then
        echo "[stop] Killing $NAME (PID $PID)..."
        kill "$PID" 2>/dev/null
    else
        # Fallback if PID file wasn't available
        slay -f "$NAME" 2>/dev/null
    fi
done

sleep 1

# ---- Force-kill anything still running -----------------------------------
for P in sensor_process compute_process safety_process logger_process watchdog_process gui_process; do
    slay -f "$P" 2>/dev/null
done

# ---- Clean SHM -----------------------------------------------------------
rm -f /dev/shmem/agm_params /dev/shmem/agm_log
rm -f "$PID_FILE"
echo "[stop] SHM cleaned"

# ---- Verify ---------------------------------------------------------------
echo ""
echo "=== Remaining AGM processes (should be empty) ==="
pidin | grep -E "sensor_process|compute_process|safety_process|logger_process|watchdog_process|gui_process" || echo "  None — clean shutdown confirmed"

echo ""
echo "=== Final metrics snapshot saved at ==="
echo "  $LOG_DIR/metrics.log"
echo ""
echo "AGM shutdown complete."
