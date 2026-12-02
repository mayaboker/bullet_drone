#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

usage() {
  cat >&2 <<'EOF'
Usage: run_target_scene.sh [options] [-- extra-launcher-args...]

Options:
  --isaac            Use Isaac Sim renderer (Godot is the default)
  --isaac-physics    Use Isaac PhysX physics (implies --isaac, requires python.sh)
  --isaac-headless   Run Isaac renderer without GUI (implies --isaac)
  --world <path>     USD world file for Isaac renderer (implies --isaac)
  --image-transport <shm|jpeg>  Image transport mode (default: shm)
  --target-usd <path>           USD file to use as the target object
  --target-scale <factor>       Uniform positive scale factor (default: 1.0)
  -h, --help         Show this help

The script runs the launcher with SITL and the target scene.
Use run_app_visual.sh in a second terminal to start bullet_visual
and bullet_app once SITL is ready.

Examples:
  tools/run_target_scene.sh                           # Godot
  tools/run_target_scene.sh --isaac                   # Isaac renderer, PyBullet physics
  tools/run_target_scene.sh --isaac-physics            # Isaac renderer + Isaac PhysX
  tools/run_target_scene.sh --isaac --world ~/ov/rivermark.usd
EOF
  exit 2
}

isaac=false
isaac_physics=false
isaac_headless=false
world=""
image_transport=""
target_usd=""
target_scale=""
extra_args=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --isaac) isaac=true; shift ;;
    --isaac-physics) isaac_physics=true; isaac=true; shift ;;
    --isaac-headless) isaac_headless=true; isaac=true; shift ;;
    --world) [[ $# -lt 2 ]] && usage; world="$2"; isaac=true; shift 2 ;;
    --image-transport) [[ $# -lt 2 ]] && usage; image_transport="$2"; shift 2 ;;
    --target-usd) [[ $# -lt 2 ]] && usage; target_usd="$2"; isaac=true; shift 2 ;;
    --target-scale) [[ $# -lt 2 ]] && usage; target_scale="$2"; shift 2 ;;
    --) shift; extra_args=("$@"); break ;;
    -h|--help) usage ;;
    *) echo "Unknown option: $1" >&2; usage ;;
  esac
done

# Auto-detect SITL binary: prefer beta_client build, fall back to in-tree
sitl_binary=""
for candidate in \
    ../beta_client/bin/betaflight_*_SITL \
    bin/betaflight_*_SITL.elf; do
  if [[ -x "$candidate" ]]; then
    sitl_binary="$candidate"
    break
  fi
done
if [[ -z "$sitl_binary" ]]; then
  echo "No SITL binary found in ../beta_client/bin/ or bin/" >&2
  exit 1
fi

launcher_args=(
  --sitl
  --sitl-binary "$sitl_binary"
  --render
  --target-scene
)
if $isaac; then
  launcher_args+=(--renderer-backend isaac)
  $isaac_headless && launcher_args+=(--isaac-headless)
  [[ -n "$world" ]] && launcher_args+=(--world "$world")
fi
[[ -n "$image_transport" ]] && launcher_args+=(--image-transport "$image_transport")
[[ -n "$target_usd" ]] && launcher_args+=(--target-usd "$target_usd")
[[ -n "$target_scale" ]] && launcher_args+=(--target-scale "$target_scale")
$isaac_physics && launcher_args+=(--physics-backend isaac)
launcher_args+=("${extra_args[@]+"${extra_args[@]}"}")

if $isaac_physics; then
  # Isaac physics imports require Isaac Sim's python.sh
  PYTHON_SH="${PYTHON_SH:-$HOME/isaacsim6.2/python.sh}"
  if [[ ! -x "$PYTHON_SH" ]]; then
    echo "python.sh not found at $PYTHON_SH — set PYTHON_SH to override" >&2
    exit 1
  fi
  export PYTHONPATH="src:libs/bullet_simulation_protocol/src:libs/bullet_image_transport/src${PYTHONPATH:+:$PYTHONPATH}"
  exec "$PYTHON_SH" -m launcher "${launcher_args[@]}"
else
  exec uv run --frozen --extra render --extra sitl --extra mavlink \
    launcher "${launcher_args[@]}"
fi
