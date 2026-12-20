#!/bin/bash
# Runs inside the nav2 image: a fresh controller_server per scene, started as
# docker/main/scripts/nav2/start_nav2_direct.sh starts it on the robot, and the
# synthetic world next to it. Called by run.sh.
set -u

# FastDDS over shared memory only: the check needs no network, and under
# qemu-user two processes do not find each other over UDP.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/check/fastdds_shm_only.xml
export ROS_DOMAIN_ID=77
export ROS_LOG_DIR=/out/roslog
export RCUTILS_LOGGING_BUFFERED_STREAM=0
mkdir -p /out/roslog

# CHECK_PARAMS_OVERLAY: a yaml inside the image (e.g. /config/nav2/progress_checker_stuck_against.yaml) laid over
# nav2_params.yaml, as NAV2_PARAMS_OVERLAYS does in start_nav2_direct.sh.
overlay=()
if [ -n "${CHECK_PARAMS_OVERLAY:-}" ]; then
    overlay=(--params-file "$CHECK_PARAMS_OVERLAY")
fi

if [ "$#" -eq 0 ]; then
    read -r -a scenes <<<"$(python3 /check/world.py --list)"
    set -- "${scenes[@]}"
fi

failed=0
for scenario in "$@"; do
    out="/out/$scenario"
    rm -rf "$out"
    mkdir -p "$out"
    "/opt/ros/${ROS_DISTRO:-humble}/lib/nav2_controller/controller_server" --ros-args \
        --params-file /config/nav2/nav2_params.yaml "${overlay[@]}" \
        -r cmd_vel:=cmd_vel_nav \
        -r /tf:=tf \
        -r /tf_static:=tf_static \
        >"$out/controller_server.log" 2>&1 &
    controller_pid=$!

    if ! python3 /check/world.py --scenario "$scenario" --out "$out" \
        --controller-log "$out/controller_server.log" 2>"$out/world.err"; then
        failed=1
        if [ ! -f "$out/summary.json" ]; then
            echo "FAIL $scenario: the world did not finish, see $scenario/world.err"
        fi
    fi

    kill -INT "$controller_pid" 2>/dev/null
    for _ in $(seq 1 50); do
        kill -0 "$controller_pid" 2>/dev/null || break
        sleep 0.1
    done
    kill -KILL "$controller_pid" 2>/dev/null
    wait "$controller_pid" 2>/dev/null
done
exit "$failed"
