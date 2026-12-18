#!/usr/bin/env bash
# Test the compiled VINS library, without starting ROS nodes or touching devices.
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
ws=$(cd "$here/../../.." && pwd -P)
source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/vins_cv_ws/install/local_setup.bash" ]]; then
    source "$HOME/vins_cv_ws/install/local_setup.bash"
fi
source "$ws/install/local_setup.bash"
cd "$ws/build/vins"
python3 - "$here" "${1:-}" <<'PY'
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

here = Path(sys.argv[1])
if sys.argv[2] not in ('', '--sfm'):
    sys.exit('Usage: bash jetson/check_gravity.bash [--sfm]')
fixture = 'test_sfm_guard' if sys.argv[2] else 'check_gravity'
cmake = Path('CMakeFiles')
if not (cmake / 'vins_lib.dir/flags.make').exists():
    sys.exit('Build with Unix Makefiles first (jetson/build.bash).')
# Reuse the local colcon build's exact dependencies; replace only the main object.
flags = {}
for line in (cmake / 'vins_lib.dir/flags.make').read_text().splitlines():
    if ' = ' in line:
        key, value = line.split(' = ', 1)
        flags[key] = shlex.split(value)
with tempfile.TemporaryDirectory(dir='.') as scratch:
    obj = Path(scratch) / 'check.o'
    exe = Path(scratch) / fixture
    link = shlex.split((cmake / 'vins_node.dir/link.txt').read_text())
    subprocess.run([link[0], *flags['CXX_DEFINES'], *flags['CXX_INCLUDES'],
                    '-O1', '-DNDEBUG', '-std=gnu++17', '-I' + str(here.parent / 'vins/src'),
                    '-c', here / (fixture + '.cpp'), '-o', obj], check=True)
    link[link.index('CMakeFiles/vins_node.dir/src/rosNodeTest.cpp.o')] = str(obj)
    link[link.index('-o') + 1] = str(exe)
    subprocess.run(link, check=True)
    subprocess.run([exe], check=True)
PY
