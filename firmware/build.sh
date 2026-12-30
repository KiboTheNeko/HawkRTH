#!/usr/bin/env bash
# Usage: firmware/build.sh [sitl | <ArduPilot board>]...     default: sitl
# Fetches ArduCopter 4.7.3, adds BreadCrumb and GuideDog, and builds it. Firmware ends up in build/firmware/.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD tag=Copter-4.7.3 ap=build/ardupilot arm=gcc-arm-none-eabi-10-2020-q4-major
[[ $# -gt 0 ]] || set -- sitl
mkdir -p build/firmware
if [[ ! -d $ap ]]; then
    git clone --depth 1 --branch $tag --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot $ap.part
    mv $ap.part $ap
fi
if ! grep -q MODE_GUIDEDOG_ENABLED $ap/ArduCopter/config.h; then
    git -C $ap apply "$root/firmware/ardupilot/copter-4.7.3.patch"
fi
# Unchanged files keep their time stamps, so that waf does not rebuild everything.
for f in firmware/core/hawk_core.{h,cpp} firmware/ardupilot/ArduCopter/*; do
    cmp -s "$f" "$ap/ArduCopter/${f##*/}" || cp "$f" $ap/ArduCopter/
done
for board; do
    if [[ $board != sitl && ! -d build/$arm ]]; then
        curl -fL https://firmware.ardupilot.org/Tools/STM32-tools/$arm-x86_64-linux.tar.bz2 | tar -xj -C build
    fi
    HAWK_DIR=$root/$ap firmware/env.sh bash -ec "./waf configure --board $board > /dev/null; ./waf -j${JOBS:-3} copter"
    if [[ $board != sitl ]]; then
        for f in $ap/build/"$board"/bin/arducopter{.apj,_with_bl.hex}; do
            [[ ! -f $f ]] || cp "$f" "build/firmware/hawkrth-$tag-$board${f##*/arducopter}"
        done
    fi
done
ls -l build/firmware
