#!/bin/bash
# Usage: run_demo.sh quick|all|mapping|nav|planning|lidar
#   planning: the mapping gets the whole terrain, as in a benchmark with known environments
#   SETTINGS=released (default) or alt: nav, planning and lidar with the released parameters, or with the
#   attitude limit of the paper (0.52 rad) and the default stop test of config.hpp (past 3, delta 1e-4)
#   lidar:    the mapping gets the simulated lidar for one second (a few percent of the cells)
set -eo pipefail
mode="${1:-quick}"
out="${OUT_DIR:-$(mktemp -d)}"
pairs="${PAIRS:-$([ "$mode" = quick ] && echo 20 || echo 200)}"
goals="${GOALS:-10}"
seed="${SEED:-0}"
maps="${MAPS:-processed_map_1 RockyDesertMesh}"
case "${SETTINGS:-released}" in
    released) settings=() ;;
    alt) settings=(max_phx:=0.52 max_phy:=0.52 past:=3 delta:=1.0e-4) ;;
    *) echo "SETTINGS must be released or alt" >&2; exit 2 ;;
esac
ROS_HOME="$(mktemp -d)"
export ROS_HOME
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
# shellcheck disable=SC1091
source /ws/devel/setup.bash
nvidia-smi --query-gpu=name,temperature.gpu --format=csv,noheader

launch_pid=""
stop_launch() {
    if [ -n "$launch_pid" ]; then
        kill -TERM "$launch_pid" 2>/dev/null || true
        wait "$launch_pid" 2>/dev/null || true
        launch_pid=""
    fi
}
trap stop_launch EXIT

start_launch() {   # log file, launch arguments
    local log="$1"
    shift
    roslaunch sebnaver_demo headless.launch "$@" > "$log" 2>&1 &
    launch_pid=$!
    until rosparam get /terrain_analyzer/elevation_map/length_pos_x > /dev/null 2>&1; do sleep 0.5; done
    sleep 2
}

run_mapping() {
    # Fig. 6: 8 m to 18 m sides at 0.1 m, 8 to 32 yaw cells
    start_launch "$out/mapping.log" planner:=false
    echo "cells,yaw,mean_ms,max_ms" > "$out/mapping.csv"
    local cells yaw line
    local sides="80 100 120 140 160 180" yaws="8 16 24 30 32"
    if [ "$mode" = quick ]; then sides="80 180" yaws="8 30"; fi
    for cells in $sides; do
        for yaw in $yaws; do
            rosparam set /terrain_analyzer/elevation_map/length_pos_x "$(python3 -c "print($cells / 10)")"
            rosparam set /terrain_analyzer/elevation_map/length_pos_y "$(python3 -c "print($cells / 10)")"
            # yaw cells = ceil((2 pi + 0.02) / resolution_yaw)
            rosparam set /terrain_analyzer/elevation_map/resolution_yaw "$(python3 -c "print(6.3032 / ($yaw - 0.01))")"
            line="$(rosrun sebnaver_demo mapping_benchmark \
                mapping_benchmark/odom:=/car_0/odometry \
                bench_cloud:=/car_0_laser_simulator/car_0_local_pointcloud/map \
                __name:=mapping_benchmark _frames:=50 2>> "$out/mapping.log" | grep '^MAPPING')"
            echo "[mapping] $cells x $cells x $yaw: $line" | tee -a "$out/mapping.log"
            echo "$line" | sed -E "s/MAPPING mean_ms=([0-9.]+) max_ms=([0-9.]+).*/$cells,$yaw,\1,\2/" >> "$out/mapping.csv"
        done
    done
    stop_launch
}

run_nav() {
    start_launch "$out/nav.log" "${settings[@]}"
    rosrun sebnaver_demo nav_test.py --goals "$goals" --csv "$out/nav.csv" | tee "$out/nav_goals.txt"
    stop_launch
}

run_pairs() {   # planning|lidar
    local map
    local launch_args=() script_args=()
    if [ "$1" = planning ]; then
        launch_args=(cloud_topic:=/known_cloud ignore_z_min:=-10.0 ignore_z_max:=10.0)
        script_args=(--known-map 1.0)
    fi
    for map in $maps; do
        echo "[$1] map $map, $pairs start/goal pairs"
        start_launch "$out/$1_$map.log" map_name:="$map.pcd" teleport:=true local_map:=20.0 \
            "${launch_args[@]}" "${settings[@]}"
        rosrun sebnaver_demo planning_benchmark.py --pairs "$pairs" --seed "$seed" --csv "$out/$1_$map.csv" \
            "${script_args[@]}"
        stop_launch
    done
}

case "$mode" in
    quick) parts="mapping nav planning" ;;
    all) parts="mapping nav planning lidar" ;;
    mapping | nav | planning | lidar) parts="$mode" ;;
    *) exec "$@" ;;
esac
for part in $parts; do
    case "$part" in
        planning | lidar) run_pairs "$part" ;;
        *) "run_$part" ;;
    esac
done
# shellcheck disable=SC2086
python3 /ws/src/sebnaver_demo/scripts/summary.py "$out" $parts
