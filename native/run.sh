set -eu
cd "$(dirname "$0")"
build=${1:-../build}
bash build.sh "$build"
python3 sculpt.py
dir=../out/Origin
mkdir -p "$dir/flex"
"$build/bfs-origin" "$dir/origin.json" "$dir/"
"$build/bfs-origin" "$dir/flex.json" "$dir/flex/"
"$build/bfs-origin" "$dir/Contact/pose.json" "$dir/Contact/"
python3 verify.py
python3 portable.py
python3 portable.py "$dir/Contact"
python3 contact_test.py "$build/bfs-origin"
