#!/usr/bin/env bash
# Soak test: run a Gazebo world headless until it has simulated a given time, and log
# whether simulation time and one sensor topic keep advancing.
# See docs/verification/mesa_aniso.md and docs/verification/large_map_rtf.md.
#
# Usage:
#   scripts/soak_test.sh <world.sdf> <sim_minutes> <out.csv> [options]
#
# Options:
#   --xvfb                 run under xvfb-run instead of EGL (needed for the ogre engine)
#   --subscribe <spec>     keep a ros_gz_bridge subscription open for the whole run, as
#                          the real stack does. Gazebo only renders a sensor while
#                          something subscribes to it. <spec> is a parameter_bridge
#                          argument, e.g. "/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan".
#                          Repeat for several sensors.
#   --check-topic <topic>  sensor topic that must publish within 5 s of every sample
#   --drive <model> <vx> <wz>
#                          send one cmd_vel to a model with the VelocityControl system;
#                          the system keeps that velocity, so the model drives in a circle.
#                          Repeat for several models.
#   --max-wall-minutes <n> stop after this much wall time even if the sim time was not
#                          reached (default: 4 x sim_minutes)
#
# Every 10 s the script records wall time, sim time, the sim/wall rate over the last
# interval and whether the sensor topic answered. A sample is a stall when sim time did
# not advance since the previous sample or the sensor topic did not answer.
#
# Rates come from the sim_time and real_time fields of the world stats message. Its
# real_time_factor field is not used: it covers only the last physics step, so single
# readings swing widely when sensors render.
#
# Exit status: 0 when the sim time was reached with no stalls, 1 otherwise.

set -u

if [ $# -lt 3 ]; then
    sed -n 2,33p "$0"
    exit 2
fi

world=$1
sim_minutes=$2
out=$3
shift 3

use_xvfb=false
check_topic=""
drives=()
subscriptions=()
max_wall_minutes=$((sim_minutes * 4))
while [ $# -gt 0 ]; do
    case $1 in
        --xvfb) use_xvfb=true; shift ;;
        --subscribe) subscriptions+=("$2"); shift 2 ;;
        --check-topic) check_topic=$2; shift 2 ;;
        --drive) drives+=("$2 $3 $4"); shift 4 ;;
        --max-wall-minutes) max_wall_minutes=$2; shift 2 ;;
        *) echo "unknown option: $1"; exit 2 ;;
    esac
done

# A leftover simulator would compete for the CPU and skew the result.
# Match the command start only, so a shell whose arguments mention "gz sim" does not count.
if pgrep -f "^gz sim" > /dev/null; then
    echo "another gz sim is running; stop it first:"
    pgrep -af "^gz sim"
    exit 1
fi

world_name=$(grep -o '<world name="[^"]*"' "$world" | head -1 | cut -d'"' -f2)
stats_topic=/world/$world_name/stats
interval=10

# Start each process in its own process group, so cleanup stops exactly those groups.
# (Matching processes by name, e.g. pkill -f "gz sim", can kill this script too.)
if $use_xvfb; then
    setsid xvfb-run -a -s "-screen 0 1024x768x24" gz sim -s -r "$world" > "$out.gz.log" 2>&1 &
else
    setsid gz sim -s -r --headless-rendering "$world" > "$out.gz.log" 2>&1 &
fi
groups=($!)

cleanup() {
    kill -- "${groups[@]/#/-}" 2>/dev/null
    sleep 5
    # gz sim can ignore SIGTERM while a gpu_lidar shuts down (gazebosim/gz-sim#4173).
    for g in "${groups[@]}"; do
        if pgrep -g "$g" > /dev/null; then
            echo "process group $g did not exit on SIGTERM; sending SIGKILL"
            kill -9 -- "-$g" 2>/dev/null
        fi
    done
    sleep 1
    for g in "${groups[@]}"; do
        pgrep -g "$g" > /dev/null && echo "WARNING: process group $g is still running"
    done
}
trap cleanup EXIT

# Print "<sim seconds> <real seconds>" from one stats message, or nothing on timeout.
read_times() {
    timeout 5 gz topic -e -n 1 -t "$stats_topic" 2>/dev/null | awk '
        /^sim_time/    { field = "sim" }
        /^real_time \{/ { field = "real" }
        /^ *sec:/  { sec[field] = $2 }
        /^ *nsec:/ { nsec[field] = $2; field = "" }
        END { if (NR) printf "%.3f %.3f\n", sec["sim"] + nsec["sim"] / 1e9, sec["real"] + nsec["real"] / 1e9 }'
}

# Wait for the world to come up.
for _ in $(seq 60); do
    [ -n "$(read_times)" ] && break
    sleep 1
done

for d in "${drives[@]}"; do
    read -r model vx wz <<< "$d"
    gz topic -t "/model/$model/cmd_vel" -m gz.msgs.Twist \
        -p "linear: {x: $vx}, angular: {z: $wz}"
done

if [ ${#subscriptions[@]} -gt 0 ]; then
    setsid ros2 run ros_gz_bridge parameter_bridge "${subscriptions[@]}" > "$out.bridge.log" 2>&1 &
    groups+=($!)
    sleep 5
fi

echo "wall_s,sim_s,rate,sensor_ok,stall" > "$out"
target_sim=$((sim_minutes * 60))
start=$(date +%s)
max_end=$((start + max_wall_minutes * 60))
read -r first_sim first_real <<< "$(read_times)"
prev_sim=$first_sim
prev_real=$first_real
last_sim=$first_sim
last_real=$first_real
stalls=0
reached=false

while :; do
    sleep "$interval"
    wall=$(( $(date +%s) - start ))

    read -r sim real <<< "$(read_times)"
    sensor_ok=1
    if [ -n "$check_topic" ]; then
        timeout 5 gz topic -e -n 1 -t "$check_topic" > /dev/null 2>&1 || sensor_ok=0
    fi

    stall=0
    if [ -z "${sim:-}" ]; then
        # No stats message at all: the simulator is not responding.
        stall=1
        rate=0
    else
        rate=$(awk -v a="$prev_sim" -v b="$sim" -v c="$prev_real" -v d="$real" \
            'BEGIN { if (d > c) printf "%.3f", (b - a) / (d - c); else print 0 }')
        if [ "$sim" = "$prev_sim" ] || [ "$sensor_ok" -eq 0 ]; then
            stall=1
        fi
        prev_sim=$sim
        prev_real=$real
        last_sim=$sim
        last_real=$real
    fi
    [ "$stall" -eq 1 ] && stalls=$((stalls + 1))
    echo "$wall,${sim:-},$rate,$sensor_ok,$stall" >> "$out"

    if awk -v s="$last_sim" -v f="$first_sim" -v t="$target_sim" 'BEGIN { exit !(s - f >= t) }'; then
        reached=true
        break
    fi
    if [ "$(date +%s)" -ge "$max_end" ]; then
        echo "stopped at the wall-time limit before reaching ${sim_minutes} sim minutes"
        break
    fi
done

awk -v stalls="$stalls" -v s0="$first_sim" -v s1="$last_sim" -v r0="$first_real" -v r1="$last_real" \
    'NR > 1 { n++ }
     END { printf "samples=%d stalls=%d sim_s=%.0f wall_s=%.0f rate=%.2f\n",
           n, stalls, s1 - s0, r1 - r0, (r1 > r0) ? (s1 - s0) / (r1 - r0) : 0 }' "$out"

$reached && [ "$stalls" -eq 0 ]
