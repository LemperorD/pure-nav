#!/usr/bin/env bash
# Optional local runtime for the C++ NeuPAN adapter.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../../.." && pwd)/.cache/neupan"
rev=d225c3862654ade30ccd19455997f615a689a670
mkdir -p "$root"
if [[ ! -d "$root/upstream" ]]; then
  git clone https://github.com/hanruihua/NeuPAN.git "$root/upstream"
  git -C "$root/upstream" checkout --detach "$rev"
fi
if [[ "$(git -C "$root/upstream" rev-parse HEAD)" != "$rev" ]]; then
  echo "Expected NeuPAN $rev in $root/upstream" >&2
  exit 1
fi
if [[ ! -x "$root/venv/bin/python" ]]; then
  uv venv --python 3.10 "$root/venv"
fi
python="$root/venv/bin/python"
uv pip install --python "$python" -r "$here/requirements.txt"
uv pip install --python "$python" --no-deps --index-url https://download.pytorch.org/whl/cpu torch==2.5.1+cpu
site="$("$python" -c 'import site; print(site.getsitepackages()[0])')"
printf '%s\n' "$root/upstream" > "$site/pure_neupan.pth"
uv pip check --python "$python"
