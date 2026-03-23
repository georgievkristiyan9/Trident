#!/usr/bin/env bash
# =============================================================================
# build.sh — Docker build helper for RoboSub 2026 Simulation
# =============================================================================
# Usage:
#   ./scripts/build.sh                  # build with default tag
#   ./scripts/build.sh --no-cache       # force full rebuild
#   ./scripts/build.sh --tag myteam/robosub:v1.2
# =============================================================================

set -euo pipefail

# ── Config ────────────────────────────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
IMAGE_NAME="${ROBOSUB_IMAGE:-robosub2026_sim}"
IMAGE_TAG="${ROBOSUB_TAG:-latest}"
FULL_TAG="${IMAGE_NAME}:${IMAGE_TAG}"

# ── Parse arguments ───────────────────────────────────────────────────────────
EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-cache)
            EXTRA_ARGS+=("--no-cache")
            shift
            ;;
        --tag)
            FULL_TAG="$2"
            shift 2
            ;;
        --tag=*)
            FULL_TAG="${1#--tag=}"
            shift
            ;;
        --push)
            PUSH_AFTER_BUILD=true
            shift
            ;;
        -h|--help)
            echo "Usage: $0 [--no-cache] [--tag NAME:TAG] [--push]"
            exit 0
            ;;
        *)
            EXTRA_ARGS+=("$1")
            shift
            ;;
    esac
done

# ── Pre-flight checks ─────────────────────────────────────────────────────────
if ! command -v docker &>/dev/null; then
    echo "[build.sh] ERROR: docker not found.  Install Docker Engine first."
    echo "           See: scripts/wsl2_gpu_setup.md"
    exit 1
fi

if ! docker info &>/dev/null; then
    echo "[build.sh] ERROR: Docker daemon is not running."
    echo "           Start it with: sudo systemctl start docker"
    exit 1
fi

# ── Print build info ──────────────────────────────────────────────────────────
echo "============================================================"
echo "  RoboSub 2026 — Docker Build"
echo "------------------------------------------------------------"
echo "  Context     : ${PROJECT_ROOT}"
echo "  Dockerfile  : ${PROJECT_ROOT}/docker/Dockerfile"
echo "  Image       : ${FULL_TAG}"
echo "  Date        : $(date '+%Y-%m-%d %H:%M:%S')"
echo "============================================================"

# ── Build ─────────────────────────────────────────────────────────────────────
cd "${PROJECT_ROOT}"

docker build \
    --file docker/Dockerfile \
    --tag "${FULL_TAG}" \
    --build-arg BUILDKIT_INLINE_CACHE=1 \
    --progress=plain \
    "${EXTRA_ARGS[@]}" \
    .

BUILD_EXIT=$?

if [[ ${BUILD_EXIT} -ne 0 ]]; then
    echo ""
    echo "[build.sh] BUILD FAILED (exit code ${BUILD_EXIT})"
    echo ""
    echo "Common fixes:"
    echo "  - Network error downloading packages: check proxy / DNS inside WSL2"
    echo "  - apt-get fails:  try --no-cache to get fresh package lists"
    echo "  - colcon build fails: check src/ package.xml for missing deps"
    exit ${BUILD_EXIT}
fi

echo ""
echo "[build.sh] Build succeeded: ${FULL_TAG}"
echo ""

# ── Optional push ─────────────────────────────────────────────────────────────
if [[ "${PUSH_AFTER_BUILD:-false}" == "true" ]]; then
    echo "[build.sh] Pushing image to registry ..."
    docker push "${FULL_TAG}"
fi

# ── Show image size ───────────────────────────────────────────────────────────
echo "Image size:"
docker image ls "${IMAGE_NAME}" --format "  {{.Repository}}:{{.Tag}}  {{.Size}}"
echo ""
echo "Next step:  ./scripts/run.sh"
