#!/usr/bin/env bash
# Start an Isaac Sim 5.1 Python process inside the platform image (robodiy-isaac51), on the container's GPU 0.
#   run_isaac.sh -m robodiy_sim.episode --task-dir ... --program ... --out ... --seed ...
#   run_isaac.sh <script.py> [args...]
# ROBODIY_AS_USER=1 drops to the unprivileged `robodiy` user first (used for every episode that runs an agent's
# program: that user cannot read /tests or write /logs/verifier).
set -euo pipefail
PY=${ROBODIY_ISAAC_PY:-/opt/conda/envs/behavior/bin/python}
export OMNI_KIT_ACCEPT_EULA=YES ACCEPT_EULA=Y PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH=/opt/robodiy/sim${PYTHONPATH:+:$PYTHONPATH}
CACHE=${ROBODIY_CACHE:-/cache/isaac}
export ROBODIY_CACHE=$CACHE XDG_CACHE_HOME=$CACHE/xdg_cache XDG_CONFIG_HOME=$CACHE/xdg_config XDG_DATA_HOME=$CACHE/xdg_data
export TMPDIR=${ROBODIY_TMP:-$CACHE/tmp}
mkdir -p "$XDG_CACHE_HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME" "$TMPDIR" "$CACHE/kit/cache" "$CACHE/kit/data" "$CACHE/kit/logs"
for f in /opt/conda/envs/behavior/lib/python3*/site-packages/torch/lib/libgomp-*.so.1; do [ -f "$f" ] && export LD_PRELOAD=$f; done
export ROBODIY_THREADS=${ROBODIY_THREADS:-4}                  # physics worker threads; 0: the main thread does it alone (the same record, and
LIB_THREADS=$ROBODIY_THREADS; [ "$LIB_THREADS" = 0 ] && LIB_THREADS=1   # two episodes then share a core well)
for v in OMP_NUM_THREADS OPENBLAS_NUM_THREADS MKL_NUM_THREADS NUMEXPR_NUM_THREADS PXR_WORK_THREAD_LIMIT; do export $v=$LIB_THREADS; done
export ROBODIY_ACTIVE_GPU=${ROBODIY_ACTIVE_GPU:-0} ROBODIY_PHYSICS_GPU=${ROBODIY_PHYSICS_GPU:-0}
cd /opt/robodiy/sim
if [ "${ROBODIY_AS_USER:-0}" = "1" ] && [ "$(id -u)" = "0" ]; then
  chown -R robodiy:robodiy "$CACHE" 2>/dev/null || true
  exec setpriv --reuid=robodiy --regid=robodiy --init-groups --reset-env -- env \
    PATH="$PATH" HOME=/home/robodiy PYTHONPATH="$PYTHONPATH" LD_PRELOAD="${LD_PRELOAD:-}" \
    OMNI_KIT_ACCEPT_EULA=YES ACCEPT_EULA=Y PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 \
    ROBODIY_CACHE="$CACHE" XDG_CACHE_HOME="$XDG_CACHE_HOME" XDG_CONFIG_HOME="$XDG_CONFIG_HOME" XDG_DATA_HOME="$XDG_DATA_HOME" \
    TMPDIR="$TMPDIR" ROBODIY_THREADS="$ROBODIY_THREADS" OMP_NUM_THREADS="$LIB_THREADS" \
    OPENBLAS_NUM_THREADS="$LIB_THREADS" MKL_NUM_THREADS="$LIB_THREADS" NUMEXPR_NUM_THREADS="$LIB_THREADS" \
    PXR_WORK_THREAD_LIMIT="$LIB_THREADS" ROBODIY_ACTIVE_GPU="$ROBODIY_ACTIVE_GPU" ROBODIY_PHYSICS_GPU="$ROBODIY_PHYSICS_GPU" \
    ROBODIY_DATA="${ROBODIY_DATA:-/var/robodiy/data}" ROBODIY_ASSETS="${ROBODIY_ASSETS:-/opt/robodiy/assets}" \
    ROBODIY_NVIDIA_ROOT="${ROBODIY_NVIDIA_ROOT:-}" ROBODIY_GENERATED="${ROBODIY_GENERATED:-}" \
    ROBODIY_TEXTURES="${ROBODIY_TEXTURES:-}" ROBODOJO_ASSETS_DIR="${ROBODOJO_ASSETS_DIR:-}" \
    ROBODIY_PRINTER_PY="${ROBODIY_PRINTER_PY:-}" ROBODIY_PRINTER="${ROBODIY_PRINTER:-}" \
    NVIDIA_DRIVER_CAPABILITIES="${NVIDIA_DRIVER_CAPABILITIES:-all}" \
    nice -n 10 "$PY" "$@"
fi
exec nice -n 10 "$PY" "$@"
