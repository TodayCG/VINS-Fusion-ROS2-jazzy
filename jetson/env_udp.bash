# Source only in new query, TF or odometry bridge shells, not camera/VINS.
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    echo 'Use source /path/to/jetson/env_udp.bash' >&2
    exit 2
fi
_vins_udp_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P) || return 1
if [[ ! -s "$_vins_udp_dir/fastdds_udp.xml" || ! -r "$_vins_udp_dir/fastdds_udp.xml" ]]; then
    echo 'Missing or unreadable Jetson UDP profile' >&2
    unset _vins_udp_dir
    return 1
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_DEFAULT_PROFILES_FILE="$_vins_udp_dir/fastdds_udp.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
unset _vins_udp_dir
