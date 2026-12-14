#!/bin/bash
# Headless SVG-MPPI evaluation demo (replaces script/eval.sh, which needs gnome-terminal,
# xdotool and a second Docker container for the simulator).
#
# For each controller in DEMO_MODES: start roscore, the F1TENTH gym bridge (Berlin map,
# DEMO_OBSTACLES random static obstacles), the controller stack of
# launch/simulation_launcher.launch (without RViz) and the upstream eval node
# (src/eval/src/eval.py), which drives DEMO_TRIALS laps and writes <mode>.csv.
# Finally docker/demo/summarize.py prints the paper's metrics and the PASS/FAIL line.
set -u

WS=${WS:-/workspace}
MODES=${DEMO_MODES:-svg_mppi}
TRIALS=${DEMO_TRIALS:-10}
OBSTACLES=${DEMO_OBSTACLES:-5}
# default thread count: the CPU quota of the container (docker run --cpus), else nproc
cpu_quota() {
    local quota period
    if [ -r /sys/fs/cgroup/cpu.max ]; then
        read -r quota period < /sys/fs/cgroup/cpu.max
        if [ "$quota" != "max" ]; then
            echo $(( (quota + period - 1) / period ))
            return
        fi
    fi
    nproc
}
THREADS=${DEMO_THREADS:-$(cpu_quota)}
FWD_COV=${DEMO_FORWARD_STEER_COV:-0.025}
MIN_SUCCESS=${DEMO_MIN_SUCCESS:-0.5}
TIMEOUT_PER_TRIAL=${DEMO_TIMEOUT_PER_TRIAL:-240}
OUT=${DEMO_OUT:-$(mktemp -d -t svg_mppi_demo.XXXXXX)}
mkdir -p "$OUT"

source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}
export ROS_HOSTNAME=${ROS_HOSTNAME:-localhost}
mkdir -p "${ROS_LOG_DIR:-/tmp/ros_home/log}"

echo "[demo] modes=${MODES} trials=${TRIALS} obstacles=${OBSTACLES} threads=${THREADS} out=${OUT}"

PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null
    done
    sleep 3
    for pid in "${PIDS[@]}"; do
        kill -KILL "$pid" 2>/dev/null
    done
    PIDS=()
}
trap cleanup EXIT

run_mode() {
    local mode=$1
    local yaml="$OUT/${mode}.yaml"
    # Parameter file: the upstream defaults with the mode selected, no visualization markers
    # and the OpenMP thread count matched to the container's CPUs.
    sed -e "s/^mpc_mode:.*/mpc_mode: \"${mode}\"/" \
        -e "s/^is_visualize_mppi:.*/is_visualize_mppi: false/" \
        -e "s/^\(\s*\)thread_num:.*/\1thread_num: ${THREADS}/" \
        "$WS/src/mppi_controller/config/mppi_controller.yaml" > "$yaml"
    if [ "$mode" = "forward_mppi" ]; then
        # first steer_cov key after "forward_mppi:" (the baseline's sampling covariance)
        awk -v cov="$FWD_COV" '
            /^forward_mppi:/ {sec=1}
            sec==1 && /^  steer_cov:/ {print "  steer_cov: " cov; sec=2; next}
            {print}' "$yaml" > "$yaml.tmp" && mv "$yaml.tmp" "$yaml"
    fi

    echo "[demo] ===== ${mode} ====="
    roscore > "$OUT/${mode}_roscore.log" 2>&1 &
    PIDS+=($!)
    for _ in $(seq 1 30); do
        rostopic list > /dev/null 2>&1 && break
        sleep 1
    done

    # Initial ego/opponent states (as script/reset_env.sh); the eval node resets them per trial.
    rosparam set /ego_initial_x 0.0
    rosparam set /ego_initial_y 0.0
    rosparam set /ego_initial_theta 3.14
    rosparam set /opp_initial_x 100.0
    rosparam set /opp_initial_y 0.0
    rosparam set /opp_initial_theta 1.57

    roslaunch f1tenth_gym_ros gym_bridge.launch num_static_obstacles:="${OBSTACLES}" \
        > "$OUT/${mode}_simulator.log" 2>&1 &
    PIDS+=($!)
    # gym_bridge.launch loads params.yaml (initial pose 0,0,0); set the eval start pose again
    sleep 2
    rosparam set /ego_initial_theta 3.14
    rosparam set /opp_initial_x 100.0
    echo "[demo] waiting for the simulator (numba JIT compilation) ..."
    if ! timeout 180 rostopic echo -n 1 /race_info > /dev/null 2>&1; then
        echo "[demo] ERROR: simulator did not start, see ${OUT}/${mode}_simulator.log"
        tail -20 "$OUT/${mode}_simulator.log"
        cleanup
        return 1
    fi

    roslaunch "$WS/launch/simulation_launcher.launch" workspace:="$WS" map_name:=berlin \
        mppi_param_path:="$yaml" use_rviz:=false > "$OUT/${mode}_controllers.log" 2>&1 &
    PIDS+=($!)
    sleep 5

    echo "[demo] running ${TRIALS} trials of ${mode} ..."
    timeout $((TRIALS * TIMEOUT_PER_TRIAL + 60)) \
        roslaunch eval_local_planner eval.launch trial_num:="${TRIALS}" eval_name:="${mode}" \
        log_dir:="$OUT" 2>&1 | grep --line-buffered -E "Trial num|Collision num|Success num|Not goal|Evaluation finished" \
        | sed -u -e 's/\x1b\[[0-9;]*m//g'
    cleanup
    if [ ! -f "$OUT/${mode}.csv" ]; then
        echo "[demo] ERROR: no result file for ${mode}; controller log tail:"
        tail -20 "$OUT/${mode}_controllers.log"
        return 1
    fi
    return 0
}

for mode in $MODES; do
    run_mode "$mode"
done

python3 "$WS/docker/demo/summarize.py" "$OUT" "$OBSTACLES" "$MIN_SUCCESS"
