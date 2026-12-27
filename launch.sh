#!/usr/bin/env bash
# Manual launcher: asks what to run, then calls run.sh. Press Enter to accept the [default].
set -euo pipefail
cd "$(dirname "$0")"

ask() {   # ask VAR "question" default
    local reply
    read -rp "$2 [$3]: " reply || true
    printf -v "$1" '%s' "${reply:-$3}"
}

ask mode "Mode: 1 fly live in RViz, 2 headless (score only), 3 replay a log" 1
case $mode in
1|2)
    ask wind "Wind: calm, steady, shift, gusty" steady
    [[ $wind =~ ^(calm|steady|shift|gusty)$ ]] || { echo "unknown wind: $wind"; exit 2; }
    ask loss "Fraction of the route flown before GPS loss (0.05-1)" 1.0
    # A random default, so a manual flight does not overwrite the reported logs.
    ask seed "Seed" $((300 + RANDOM % 700))
    log=results/gazebo_full_${wind}_${loss}_${seed}.csv
    if [[ -e $log ]]; then
        ask ok "$log exists and will be overwritten. Continue? y/n" n
        [[ $ok == y ]] || exit 0
    fi
    cmd=(./run.sh headless "$wind" "$loss" "$seed")
    if [[ $mode == 1 ]]; then
        ask gui "Also open the Gazebo window? y/n" n
        cmd[1]=fly
        [[ $gui == y ]] && export GAZEBO_GUI=1
        echo "Close the RViz window to stop."
    fi ;;
3)
    logs=(results/*.csv)
    [[ -e ${logs[0]} ]] || { echo "no logs in results/ yet"; exit 1; }
    PS3="Log number: "
    select log in "${logs[@]}"; do [[ -n $log ]] && break; done
    [[ -n ${log:-} ]] || exit 1
    ask speed "Playback speed" 8
    cmd=(./run.sh replay "$log" "$speed") ;;
*)
    echo "unknown mode: $mode"; exit 2 ;;
esac

echo "Running: ${GAZEBO_GUI:+GAZEBO_GUI=1 }${cmd[*]}"
exec "${cmd[@]}"
