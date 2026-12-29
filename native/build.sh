set -eu
cd "$(dirname "$0")"
build=${1:-../build}
cmake -S .. -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target bfs-origin
