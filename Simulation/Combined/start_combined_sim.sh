#!/usr/bin/env bash
set -e

PROJ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-$PROJ_DIR/build}"
ARDUPILOT_DIR="$HOME/src/ardupilot"
VENV_ACTIVATE="$ARDUPILOT_DIR/.v_env/bin/activate"

export QT_QPA_PLATFORM=xcb
export QT_QPA_FONTDIR=/usr/share/fonts/dejavu-sans-fonts
export MUJOCO_GL="${MUJOCO_GL:-egl}"

[ -f "$VENV_ACTIVATE" ] && source "$VENV_ACTIVATE"

mkdir -p "$BUILD_DIR/sitl_quad" "$BUILD_DIR/sitl_rover" "$BUILD_DIR/logs"

# Auto-compile C++ physics bridge into build/ if missing or source was modified
BRIDGE_BIN="$BUILD_DIR/mujoco_physics_bridge"
BRIDGE_SRC="$PROJ_DIR/mujoco_physics_bridge.cpp"
if [ ! -f "$BRIDGE_BIN" ] || [ "$BRIDGE_SRC" -nt "$BRIDGE_BIN" ]; then
    echo "[0/4] Source updated — compiling build/mujoco_physics_bridge..."
    MJ_PKG=$(python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
    MJ_SO=$(ls "$MJ_PKG"/libmujoco.so* | head -n 1)
    g++ -O3 -std=c++17 "$BRIDGE_SRC" \
        -I"$MJ_PKG/include" "$MJ_SO" -Wl,-rpath,"$MJ_PKG" \
        -lpthread -lrt -o "$BRIDGE_BIN"
fi

# Auto-generate terrain into build/ if missing or generator script was modified
TERRAIN_BIN="$BUILD_DIR/utah_terrain.bin"
TERRAIN_SRC="$PROJ_DIR/generate_utah_terrain.py"
if [ ! -f "$TERRAIN_BIN" ] || [ "$TERRAIN_SRC" -nt "$TERRAIN_BIN" ]; then
    echo "[0/4] Generating build/utah_terrain.bin..."
    python3 "$TERRAIN_SRC" "$TERRAIN_BIN"
fi

PIDS=()
cleanup() {
    echo ""
    echo "[SHUTDOWN] Stopping all simulation processes..."
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    rm -f /dev/shm/urc_sim_shm
    echo "[SHUTDOWN] Complete."
}
trap cleanup EXIT INT TERM

SPEEDUP_ARG=""
if [ -n "$SIM_SPEEDUP" ] && [ "$SIM_SPEEDUP" != "1" ]; then
    SPEEDUP_ARG="--speedup $SIM_SPEEDUP"
fi

echo "[1/4] Launching C++ Physics Bridge & Python Vision/ROS3 Node..."
"$BRIDGE_BIN" "$PROJ_DIR/combined_world.xml" > "$BUILD_DIR/logs/cpp_physics.log" 2>&1 &
PIDS+=($!)

sleep 1

python3 -u "$PROJ_DIR/vision_ros_node.py" > "$BUILD_DIR/logs/vision_stdout.log" 2>&1 &
PIDS+=($!)

sleep 2

echo "[2/4] Launching ArduCopter SITL (Instance 0 -> UDP 9002, MAVLink TCP 5760)..."
(
    cd "$BUILD_DIR/sitl_quad"
    "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
        -v ArduCopter -f JSON --model JSON -I 0 --sysid 1 --no-rebuild \
        --custom-location=-35.363261,149.165230,584,0 \
        --add-param-file="$PROJ_DIR/quad.param" \
        $SPEEDUP_ARG \
        --no-mavproxy
) > "$BUILD_DIR/logs/sitl_quad.log" 2>&1 &
PIDS+=($!)

echo "[3/4] Launching ArduRover SITL (Instance 1 -> UDP 9012, MAVLink TCP 5770)..."
(
    cd "$BUILD_DIR/sitl_rover"
    "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
        -v Rover -f JSON --model JSON -I 1 --sysid 2 --no-rebuild \
        --custom-location=-35.363261,149.165230,584,0 \
        --add-param-file="$PROJ_DIR/rover.param" \
        $SPEEDUP_ARG \
        --no-mavproxy
) > "$BUILD_DIR/logs/sitl_rover.log" 2>&1 &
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
