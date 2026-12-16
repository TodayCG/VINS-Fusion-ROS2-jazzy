# Source in each shell before starting ROS processes. Does not start a node.
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    echo 'Use source /path/to/jetson/env.bash' >&2
    exit 2
fi
_vins_profile_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P) || return 1
if [[ ! -r "$_vins_profile_dir/fastdds_shm_64m.xml" ]]; then
    echo 'Missing Jetson Fast DDS profile' >&2
    unset _vins_profile_dir
    return 1
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_DEFAULT_PROFILES_FILE="$_vins_profile_dir/fastdds_shm_64m.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
unset _vins_profile_dir
export VINS_HOLD_WEAK_DEPTH=1 VINS_REBUILD_GRAVITY=1
