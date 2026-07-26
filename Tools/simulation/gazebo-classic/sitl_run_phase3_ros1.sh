#!/usr/bin/env bash
# Phase 3-only ROS 1 Gazebo Classic launcher.  It leaves the shared
# sitl_run.sh and all world files unchanged, while loading the ROS API
# system plugin at gzserver process start (before camera plugins initialize).
# The upstream sitl_run.sh intentionally reads several optional environment
# variables without defaults.  Do not enable nounset before sourcing it.
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ros_plugin_dir="${GAZEBO_ROS_PLUGIN_DIR:-/opt/ros/noetic/lib}"
ros_api_plugin="${ros_plugin_dir}/libgazebo_ros_api_plugin.so"

if [[ ! -f "$ros_api_plugin" ]]; then
    echo "Phase 3 ROS 1 Gazebo plugin is unavailable: $ros_api_plugin" >&2
    exit 2
fi

# Preserve any caller- or PX4-provided plugin path. sitl_run.sh subsequently
# appends its PX4 build directory, so this path remains available throughout.
export GAZEBO_PLUGIN_PATH="${ros_plugin_dir}${GAZEBO_PLUGIN_PATH:+:${GAZEBO_PLUGIN_PATH}}"

gzserver() {
    # The generic launcher invokes gzserver unqualified.  Keep every original
    # argument intact and add the ROS 1 API system plugin before its world.
    command gzserver -s libgazebo_ros_api_plugin.so "$@"
}

# sitl_run.sh sends the spawn request as soon as gzserver accepts transport
# traffic. This Phase 3 world can accept that request before its factory is
# ready, silently dropping the model. Wait for the ROS factory service, then
# use its standard one-time model-spawn operation and confirm the model reached
# the world before allowing PX4 to start. This is initial SITL setup only: it
# does not subscribe to, move, or control the vehicle. Shared sitl_run.sh stays
# untouched.
gz() {
    if [[ "$1" != "model" ]]; then
        command gz "$@"
        return
    fi

    local model_name=""
    local model_file=""
    local argument
    for argument in "$@"; do
        if [[ "$argument" == --model-name=* ]]; then
            model_name="${argument#--model-name=}"
        elif [[ "$argument" == --spawn-file=* ]]; then
            model_file="${argument#--spawn-file=}"
        fi
    done

    if [[ -z "$model_name" || -z "$model_file" || ! -f "$model_file" || ! -f "${world_path:-}" ]]; then
        command gz "$@"
        return
    fi

    local world_name
    world_name="$(sed -n 's/.*<world name=["'"']\([^"'"']*\)["'"'].*/\1/p' "$world_path" | head -n 1)"
    if [[ -z "$world_name" ]]; then
        command gz "$@"
        return
    fi

    local attempt world_models
    for attempt in $(seq 1 20); do
        if rosservice list 2>/dev/null | grep -qx '/gazebo/spawn_sdf_model'; then
            break
        fi
        sleep 1
    done

    if ! rosrun gazebo_ros spawn_model -sdf -file "$model_file" -model "$model_name" -x 1.01 -y 0.98 -z 0.83; then
        # Do not hide the ROS/Gazebo diagnostic or let the generic launcher
        # continue into PX4 without an aircraft.  This function is called from
        # a pipeline by the upstream launcher, so report its failure through
        # the existing "Gazebo is not running" sentinel below.
        echo "Phase 3 model spawn command failed: $model_name" >&2
        echo "An instance of Gazebo is not running."
        return 1
    fi

    for attempt in $(seq 1 10); do
        world_models="$(rosservice call /gazebo/get_world_properties '{}' 2>/dev/null || true)"
        if grep -Fqx "  - $model_name" <<<"$world_models"; then
            return
        fi
        sleep 1
    done

    # This exact text is consumed by the upstream while-loop. The function is
    # invoked on the left side of a pipeline, so exiting here would only exit a
    # subshell and let the generic launcher start PX4 prematurely.
    echo "An instance of Gazebo is not running."
}

if [[ "$#" -lt 6 ]]; then
    echo "usage: sitl_bin debugger model world src_path build_path" >&2
    exit 2
fi

sitl_bin="$1"
model="$3"
src_path="$5"
build_path="$6"
rootfs="$build_path/rootfs"
# The generic sitl_run.sh exports this canonical name before starting PX4.
# Keep that airframe-selection contract in the dedicated ROS 1 launcher so
# rcS loads the isolated 22000 configuration and its G3 parameters.
export PX4_SIM_MODEL="gazebo-classic_${model}"
world_path="${PX4_SITL_WORLD:-$src_path/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/empty.world}"
model_file="$src_path/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/$model/$model.sdf"
# A SITL-only initial condition may supply the complete world pose. These are
# consumed once by spawn_model and never form a runtime Gazebo control path.
# The default is (0, 1, 0.2), yaw=-pi/4 (quaternion z=-0.382683, w=0.923880).
phase3_ground_spawn_x="${PHASE3_GROUND_SPAWN_X:-0.0}"
phase3_ground_spawn_y="${PHASE3_GROUND_SPAWN_Y:-1.0}"
phase3_ground_spawn_z="${PHASE3_GROUND_SPAWN_Z:-0.2}"
phase3_ground_spawn_yaw_rad="${PHASE3_GROUND_SPAWN_YAW_RAD:--0.7853981633974483}"

source "$src_path/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$src_path" "$build_path"
gzserver "$world_path" &
sim_pid=$!
gui_pid=""
cleanup() {
    [[ -n "$gui_pid" ]] && kill "$gui_pid" 2>/dev/null || true
    kill "$sim_pid" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 20); do
    rosservice list 2>/dev/null | grep -qx '/gazebo/spawn_sdf_model' && break
    sleep 1
done

rosrun gazebo_ros spawn_model -sdf -file "$model_file" -model "$model" -x "$phase3_ground_spawn_x" -y "$phase3_ground_spawn_y" -z "$phase3_ground_spawn_z" -Y "$phase3_ground_spawn_yaw_rad"

for _ in $(seq 1 10); do
    rosservice call /gazebo/get_world_properties '{}' 2>/dev/null | grep -Fqx "  - $model" && break
    sleep 1
done
rosservice call /gazebo/get_world_properties '{}' 2>/dev/null | grep -Fqx "  - $model" || {
    echo "Phase 3 model spawn was not confirmed: $model" >&2
    exit 1
}

# The ROS 1 wrapper owns gzserver so that the ROS API system plugin loads
# before the model camera plugin.  It must still preserve the upstream GUI
# contract: gui:=true leaves HEADLESS unset and starts the Gazebo client.
if [[ -z "${HEADLESS:-}" ]]; then
    sleep 3
    nice -n 20 gzclient --verbose --gui-client-plugin libgazebo_user_camera_plugin.so &
    gui_pid=$!
fi

mkdir -p "$rootfs"
pushd "$rootfs" >/dev/null
"$sitl_bin" ${NO_PXH:+-d} "$build_path/etc"
popd >/dev/null
