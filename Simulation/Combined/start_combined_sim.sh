#!/usr/bin/env bash
set -e

PROJ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="$HOME/src/ardupilot"
VENV_ACTIVATE="$ARDUPILOT_DIR/.v_env/bin/activate"

export QT_QPA_PLATFORM=xcb
export QT_QPA_FONTDIR=/usr/share/fonts/dejavu-sans-fonts
[ -f "$VENV_ACTIVATE" ] && source "$VENV_ACTIVATE"

mkdir -p "$PROJ_DIR/sitl_quad" "$PROJ_DIR/sitl_rover"

PIDS=()
cleanup() {
    echo ""
    echo "[SHUTDOWN] Stopping all simulation processes..."
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    echo "[SHUTDOWN] Complete."
}
trap cleanup EXIT INT TERM

echo "[1/4] Launching Unified MuJoCo World Bridge (Quad:9002, Rover:9012)..."
python3 -u "$PROJ_DIR/mujoco_combined_bridge.py" > "$PROJ_DIR/sitl_quad/combined_bridge.log" 2>&1 &
PIDS+=($!)

sleep 2

echo "[2/4] Launching ArduCopter SITL (Instance 0 -> UDP 9002, MAVLink TCP 5760)..."
(
    cd "$PROJ_DIR/sitl_quad"
    "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
        -v ArduCopter -f JSON --model JSON -I 0 --sysid 1 --no-rebuild \
        --custom-location=-35.363261,149.165230,584,0 \
        --add-param-file="$PROJ_DIR/quad.param" \
        --no-mavproxy
) > "$PROJ_DIR/sitl_quad/sitl.log" 2>&1 &
PIDS+=($!)

echo "[3/4] Launching ArduRover SITL (Instance 1 -> UDP 9012, MAVLink TCP 5770)..."
(
    cd "$PROJ_DIR/sitl_rover"
    "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
        -v Rover -f JSON --model JSON -I 1 --sysid 2 --no-rebuild \
        --custom-location=-35.363261,149.165230,584,0 \
        --add-param-file="$PROJ_DIR/rover.param" \
        --no-mavproxy
) > "$PROJ_DIR/sitl_rover/sitl.log" 2>&1 &
PIDS+=($!)

echo "[4/4] Waiting 5s for EKF3 and MAVLink heartbeats..."
sleep 5

echo "quad" > /tmp/urc_active_vehicle

if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="Quadcopter GCS (14551)" -- bash -c "source '$VENV_ACTIVATE' 2>/dev/null; python3 '$PROJ_DIR/quad_gcs.py'; exec bash"
    gnome-terminal --title="Rover GCS (14561)" -- bash -c "source '$VENV_ACTIVATE' 2>/dev/null; python3 '$PROJ_DIR/rover_gcs.py'; exec bash"
elif command -v tmux >/dev/null 2>&1; then
    tmux kill-session -t urc_sim 2>/dev/null || true
    tmux new-session -d -s urc_sim "source '$VENV_ACTIVATE'; python3 '$PROJ_DIR/quad_gcs.py'; read -p 'Quad GCS exited. Press Enter...'"
    tmux split-window -h -t urc_sim "source '$VENV_ACTIVATE'; python3 '$PROJ_DIR/rover_gcs.py'; read -p 'Rover GCS exited. Press Enter...'"
    tmux attach-session -t urc_sim
else
    echo "Open two terminals and run:"
    echo "  python3 $PROJ_DIR/quad_gcs.py"
    echo "  python3 $PROJ_DIR/rover_gcs.py"
fi

wait
