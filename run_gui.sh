#!/usr/bin/env bash
# 强制用 NVIDIA 独显跑 GUI（on-demand 模式下默认是核显）
# 用法：./run_gui.sh   （可附加 main.py 的参数）
set -e
cd "$(dirname "$0")"

PY=/home/wsy/anaconda3/envs/torch_clean/bin/python
if [ ! -x "$PY" ]; then
  echo "[run_gui] python not found: $PY" >&2
  exit 1
fi

export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia

echo "[run_gui] GPU offload: __NV_PRIME_RENDER_OFFLOAD=1, GLX=nvidia"
echo "[run_gui] python: $PY"

# 预检：打印当前 OpenGL renderer（失败不阻塞）
if command -v glxinfo >/dev/null 2>&1; then
  RENDERER=$(glxinfo -B 2>/dev/null | sed -n 's/^.*OpenGL renderer string: //p' | head -1 || true)
  echo "[run_gui] OpenGL renderer: ${RENDERER:-unknown}"
fi
exec "$PY" main.py "$@"
