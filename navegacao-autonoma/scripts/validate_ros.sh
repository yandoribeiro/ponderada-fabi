#!/usr/bin/env bash
# Live ROS integration with Pygame's non-graphical video driver.
set -euo pipefail

repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_root"
command -v ros2 >/dev/null || {
    echo 'Carregue o ROS e install/setup.bash antes de executar este script.' >&2
    exit 1
}
output=${1:-results/ros-smoke}
mkdir -p "$output"
export SDL_VIDEODRIVER=dummy
export SDL_AUDIODRIVER=dummy
simulator_executable="$(ros2 pkg prefix cg)/lib/cg/maze"
"$simulator_executable" --map navigation_cycles.csv >"$output/simulator.log" 2>&1 &
simulator_pid=$!
cleanup() {
    kill "$simulator_pid" 2>/dev/null || true
    wait "$simulator_pid" 2>/dev/null || true
}
trap cleanup EXIT
timeout 180s ros2 run cg_navigation navigate --mode demo \
    --map navigation_cycles.csv --move-delay 0 --output "$output"
python3 - "$output" <<'PY'
import json
from pathlib import Path
import sys

output = Path(sys.argv[1])
first = json.loads((output / 'part1.json').read_text())
second = json.loads((output / 'part2.json').read_text())
assert first['execution_backend'] == second['execution_backend'] == 'ros'
assert first['status'] == second['status'] == 'reached'
assert first['distance'] == second['distance'] == 8
assert second['comparison']['passed']
print('Integração ROS aprovada: duas rotas idênticas de 8 movimentos.')
PY
