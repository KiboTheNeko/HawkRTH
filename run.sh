#!/usr/bin/env bash
# Usage: ./run.sh fly [calm|steady|shift|gusty] [loss 0.05-1] [seed] [config]   Gazebo flight, live in RViz
#        ./run.sh headless [same options]                                        Gazebo flight, log and score only
#        ./run.sh replay results/<log>.csv [speed]                                recorded flight in RViz
# GAZEBO_GUI=1 ./run.sh fly also opens the Gazebo window.
set -euo pipefail
cd "$(dirname "$0")"
mode=${1:-fly}
[[ $mode == fly || $mode == headless || $mode == replay ]] || { sed -n '2,5p' "$0"; exit 2; }
shift || true
mkdir -p results
opts=(-v "$PWD:/g:ro" -v "$PWD/results:/g/results" -e GZ_SIM_RESOURCE_PATH=/g/models -e LIBGL_ALWAYS_SOFTWARE=1
      -e "GZ_PARTITION=guidedog-$$" -e PYTHONDONTWRITEBYTECODE=1 -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1)
if [[ $mode != headless ]]; then
    opts+=(-e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    [[ -f ${XAUTHORITY:-} ]] && opts+=(-v "$XAUTHORITY:/tmp/Xauthority:ro" -e XAUTHORITY=/tmp/Xauthority)
fi
exec podman run --rm --name "guidedog-$mode-$$" "${opts[@]}" -e "GAZEBO_GUI=${GAZEBO_GUI:-}" \
    localhost/spray-sim:gz bash -ec '
    source /opt/ros/jazzy/setup.bash
    cd /g
    mode=$1; shift
    if [[ $mode == replay ]]; then
        python3 scripts/viewer.py "${1:?give a CSV from results/}" --speed "${2:-8}" &
        exec rviz2 -d rviz/guidedog.rviz
    fi
    wind=${1:-steady} loss=${2:-1.0} seed=${3:-1} config=${4:-full}
    log=results/gazebo_${config}_${wind}_${loss}_${seed}.csv
    rm -f "$log"
    fly=(python3 scripts/fly.py --plant gazebo --wind "$wind" --loss "$loss" --seed "$seed" --config "$config" --csv "$log")
    if [[ $mode == headless ]]; then
        "${fly[@]}" | tee "${log%.csv}.json"; exit
    fi
    python3 scripts/viewer.py "$log" --speed 0 &
    if [[ -n $GAZEBO_GUI ]]; then gz sim -g & fi
    "${fly[@]}" | tee "${log%.csv}.json" &
    rviz2 -d rviz/guidedog.rviz' bash "$mode" "$@"
