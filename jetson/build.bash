#!/usr/bin/env bash
# The repository must be under <workspace>/src/.
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
if [[ $(basename "$(dirname "$repo")") != src ]]; then
    echo 'Clone the repository inside a colcon workspace src/ directory.' >&2
    exit 2
fi
cd "$repo/../.."
source /opt/ros/jazzy/setup.bash
ceres_dir=${Ceres_DIR:-"$HOME/vins_deps/ceres-2.1.0/lib/cmake/Ceres"}
if [[ ! -f "$ceres_dir/CeresConfig.cmake" ]]; then
    echo "Cannot find Ceres 2.1.0 at $ceres_dir; set Ceres_DIR first." >&2
    exit 2
fi
args=(-DCMAKE_BUILD_TYPE=Release "-DCeres_DIR=$ceres_dir")
if [[ -f "$HOME/vins_cv_ws/install/local_setup.bash" ]]; then
    source "$HOME/vins_cv_ws/install/local_setup.bash"
    args+=("-Dcv_bridge_DIR=$HOME/vins_cv_ws/install/cv_bridge/share/cv_bridge/cmake")
fi
MAKEFLAGS='-j2 -l2' CMAKE_BUILD_PARALLEL_LEVEL=2 \
    colcon build --base-paths "$repo/camera_models" "$repo/vins" \
    --executor sequential --packages-up-to vins --cmake-clean-cache --cmake-args "${args[@]}"
