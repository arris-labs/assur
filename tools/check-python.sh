#!/bin/sh
set -eu

repo_dir=$(cd "$(dirname "$0")/.." && pwd)
check_dir=$(mktemp -d)
trap 'rm -rf "$check_dir"' EXIT
trap 'exit 1' HUP INT TERM

cd "$repo_dir"
uv build --wheel --out-dir "$check_dir"
if test -n "${ASSUR_CHECK_PYTHON:-}"; then
    uv venv --python "$ASSUR_CHECK_PYTHON" "$check_dir/venv"
else
    uv venv "$check_dir/venv"
fi
uv pip install --python "$check_dir/venv/bin/python" "$check_dir"/*.whl

# Execute the README examples using the same installed wheel as the tests.
awk '
    /^```python$/ { example = 1; next }
    example && /^```$/ { example = 0; print ""; next }
    example { print }
' README.md > "$check_dir/example.py"
test -s "$check_dir/example.py"
cd "$check_dir"
venv/bin/python -IB example.py
venv/bin/python -IB -m unittest discover -s "$repo_dir/tests/python" "$@"
