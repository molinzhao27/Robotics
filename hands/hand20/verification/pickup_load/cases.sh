#!/usr/bin/env bash
# Explicit groups for bounded foreground replay. Each completed case is durable.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
replay() { bash "$here/replay.sh" "$@"; }
holds=(fit_stop_95_nominal fit_strip_32_nominal fit_stop_105_nominal fit_strip_40_nominal)
drops=(fit_stop_95_release fit_strip_32_release fit_stop_105_release fit_strip_40_release)
primary=(fit_stop,95 fit_strip,32)
edges=(fit_stop,105 fit_strip,40)
case "$1" in
    stage)
        replay stage
        replay terminals ;;
    ladder)
        replay screen fit_stop,{95,105,115,32,50,75,125} fit_strip,{32,40,50,95,125,150,200,250,300,400,500} cylinder,95
        replay tap ;;
    controls)
        replay screen fit_stop,95,{release,unpowered,held_open,near_zero,half_step} fit_strip,32,{release,unpowered,held_open,slick,half_step}
        replay screen fit_stop,105,{release,half_step} fit_strip,40,{release,half_step} fit_stop,75,{left,right,mu20} fit_stop,95,mu20 fit_strip,32,{left,right,mu20} fit_strip,40,{left,right,mu20}
        replay screen fit_stop,105,{unpowered,held_open,near_zero} fit_strip,40,{unpowered,held_open,slick} ;;
    return)
        replay place "${primary[@]}" "${edges[@]}" fit_stop,95,half_step fit_strip,32,half_step
        replay place fit_stop,95,release fit_strip,32,release fit_stop,105,release fit_strip,40,release
        replay settle fit_strip,32 fit_strip,40 fit_strip,32,half_step
        replay identity ;;
    profiles)
        replay profile_trace "${holds[@]/#/screen/}" "${holds[@]/#/place/}" "${drops[@]/#/drop/}"
        replay profile_trace screen/fit_stop_{32,50,75}_nominal ;;
    samples)
        replay thumb_refs --all-refs "${holds[@]}"
        replay moving "${holds[@]}"
        replay moving --phase place "${holds[@]}"
        replay moving --phase drop "${drops[@]}" ;;
    guard)
        replay guarded "${holds[@]}"
        replay guarded --phase place "${holds[@]:0:2}"
        replay guarded --phase place "${holds[@]:2:2}"
        replay guarded --phase drop "${drops[@]:0:2}"
        replay guarded --phase drop "${drops[@]:2:2}" ;;
    verify)
        replay verify fit_stop,95 fit_stop,105
        replay verify fit_strip,32
        replay verify fit_strip,40 ;;
    block-controls)
        replay verify fit_stop,{95,105},{half_step,held_open,release,near_zero,unpowered}
        replay controls fit_stop,95 fit_stop,105 ;;
    wrap-controls)
        for mode in half_step release held_open slick unpowered; do
            replay verify fit_strip,32,"$mode"
        done
        replay controls fit_strip,32 ;;
    release-clearance)
        replay clearance "${holds[@]/#/place/}" "${drops[@]/#/drop/}" ;;
    results)
        replay report
        replay test -v ;;
    *) echo 'Use an explicit group documented in README.md' >&2; exit 2 ;;
esac
