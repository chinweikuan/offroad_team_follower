#!/usr/bin/env bash
# Soak test: run a Gazebo world headless for a fixed time and log whether simulation
# time and one sensor topic keep advancing. Written to check the Mesa llvmpipe
# anisotropic-filtering hang (docs/verification/mesa_aniso.md).
#
# Usage:
#   scripts/soak_test.sh <world.sdf> <minutes> <out.csv> [options]
#
# Options:
#   --xvfb                 run under xvfb-run instead of EGL (needed for the ogre engine)
#   --check-topic <topic>  sensor topic that must publish within 5 s of every sample
#   --drive <model> <vx> <wz>
#                          send one cmd_vel to a model with the VelocityControl system;
#                          the system keeps that velocity, so the model drives in a circle.
#                          Repeat for several models.
#
# Every 10 s the script records wall time, sim time, real-time factor and whether the
# sensor topic answered. A sample is a stall when sim time did not advance since the
# previous sample or the sensor topic did not answer.

set -u

if [ $# -lt 3 ]; then
    sed -n 2,20p "$0"
    exit 2
fi

world=$1
minutes=$2
out=$3
shift 3

use_xvfb=false
check_topic=""
drives=()
while [ $# -gt 0 ]; do
    case $1 in
        --xvfb) use_xvfb=true; shift ;;
        --check-topic) check_topic=$2; shift 2 ;;
        --drive) drives+=("$2 $3 $4"); shift 4 ;;
        *) echo "unknown option: $1"; exit 2 ;;
    esac
done

world_name=$(grep -o '<world name="[^"]*"' "$world" | head -1 | cut -d'"' -f2)
stats_topic=/world/$world_name/stats
interval=10

# Start Gazebo in its own process group, so cleanup can stop exactly that group.
# (Matching processes by name, e.g. pkill -f "gz sim", can kill this script too.)
if $use_xvfb; then
    setsid xvfb-run -a -s "-screen 0 1024x768x24" gz sim -s -r "$world" > "$out.gz.log" 2>&1 &
else
    setsid gz sim -s -r --headless-rendering "$world" > "$out.gz.log" 2>&1 &
fi
gz_pgid=$!
trap 'kill -- -$gz_pgid 2>/dev/null' EXIT

# Wait for the world to come up.
for _ in $(seq 60); do
    timeout 5 gz topic -e -n 1 -t "$stats_topic" > /dev/null 2>&1 && break
    sleep 1
done

for d in "${drives[@]}"; do
    read -r model vx wz <<< "$d"
    gz topic -t "/model/$model/cmd_vel" -m gz.msgs.Twist \
        -p "linear: {x: $vx}, angular: {z: $wz}"
done

echo "wall_s,sim_s,rtf,sensor_ok,stall" > "$out"
start=$(date +%s)
end=$((start + minutes * 60))
prev_sim=""
stalls=0
samples=0

while [ "$(date +%s)" -lt "$end" ]; do
    sleep "$interval"
    wall=$(( $(date +%s) - start ))

    stats=$(timeout 5 gz topic -e -n 1 -t "$stats_topic" 2>/dev/null)
    # The first sec/nsec pair in the message is sim_time.
    sec=$(echo "$stats" | grep -m1 -A2 '^sim_time' | grep -m1 '^ *sec:' | awk '{print $2}')
    nsec=$(echo "$stats" | grep -m1 -A3 '^sim_time' | grep -m1 '^ *nsec:' | awk '{print $2}')
    rtf=$(echo "$stats" | grep -m1 '^real_time_factor' | awk '{print $2}')
    sim=$(awk -v s="${sec:-0}" -v n="${nsec:-0}" 'BEGIN { printf "%.3f", s + n / 1e9 }')

    sensor_ok=1
    if [ -n "$check_topic" ]; then
        timeout 5 gz topic -e -n 1 -t "$check_topic" > /dev/null 2>&1 || sensor_ok=0
    fi

    stall=0
    if [ "$sensor_ok" -eq 0 ] || [ -z "$stats" ] || [ "$sim" = "$prev_sim" ]; then
        stall=1
        stalls=$((stalls + 1))
    fi
    prev_sim=$sim
    samples=$((samples + 1))

    echo "$wall,$sim,${rtf:-0},$sensor_ok,$stall" >> "$out"
done

awk -F, -v stalls="$stalls" 'NR > 1 { n++; s += $3; if (min == "" || $3 < min) min = $3 }
    END { printf "samples=%d stalls=%d mean_rtf=%.2f min_rtf=%.2f\n", n, stalls, s / n, min }' "$out"
