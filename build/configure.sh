#!/usr/bin/env bash
# configure.sh — configure and build HybridOctree_Hex
# Usage: bash configure.sh [options]
#   --build-type  Release|Debug|RelWithDebInfo  (default: Release)
#   --generator   "Unix Makefiles"|"Ninja"       (default: Unix Makefiles)
#   --jobs        N                              (default: nproc)
#   --prefix      /install/path                 (default: <repo>/install)
#   --clean                                      rebuild from scratch
#   --help

set -euo pipefail

# ─── Locate repo root ────────────────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SOURCE_DIR="${REPO_ROOT}/HybridOctree_Hex"
BUILD_DIR="${SCRIPT_DIR}/build_output"
INSTALL_DIR="${REPO_ROOT}/install"

# ─── Defaults ────────────────────────────────────────────────────────────────
BUILD_TYPE="Release"
GENERATOR="Unix Makefiles"
JOBS="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)"
CLEAN=0

# ─── Parse arguments ─────────────────────────────────────────────────────────
while [[ $# -gt 0 ]]; do
    case "$1" in
        --build-type)  BUILD_TYPE="$2";  shift 2 ;;
        --generator)   GENERATOR="$2";   shift 2 ;;
        --jobs)        JOBS="$2";         shift 2 ;;
        --prefix)      INSTALL_DIR="$2";  shift 2 ;;
        --clean)       CLEAN=1;           shift   ;;
        --help|-h)
            sed -n '2,8p' "$0"
            exit 0
            ;;
        *) echo "Unknown option: $1"; exit 1 ;;
    esac
done

# ─── Colour helpers ───────────────────────────────────────────────────────────
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
info()  { echo -e "${GREEN}[INFO]${NC}  $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
error() { echo -e "${RED}[ERROR]${NC} $*" >&2; exit 1; }

# ─── Check dependencies ───────────────────────────────────────────────────────
info "Checking build dependencies..."

check_tool() {
    local tool="$1" hint="${2:-}"
    if ! command -v "$tool" &>/dev/null; then
        error "'$tool' not found. ${hint}"
    fi
    info "  Found $tool: $(command -v "$tool")"
}

check_tool cmake   "Install cmake >= 3.14 (apt install cmake / brew install cmake)"
check_tool make    "Install build-essential (apt install build-essential)"
check_tool g++     "Install g++ >= 11     (apt install g++ / brew install gcc)"

CMAKE_VERSION=$(cmake --version | head -1 | awk '{print $3}')
CMAKE_MAJOR=$(echo "$CMAKE_VERSION" | cut -d. -f1)
CMAKE_MINOR=$(echo "$CMAKE_VERSION" | cut -d. -f2)
if [[ "$CMAKE_MAJOR" -lt 3 ]] || { [[ "$CMAKE_MAJOR" -eq 3 ]] && [[ "$CMAKE_MINOR" -lt 14 ]]; }; then
    error "CMake >= 3.14 required (found ${CMAKE_VERSION})"
fi
info "  CMake version: ${CMAKE_VERSION}"

GXX_VERSION=$(g++ -dumpfullversion -dumpversion 2>/dev/null || g++ --version | head -1 | grep -oE '[0-9]+\.[0-9]+' | head -1)
info "  g++ version: ${GXX_VERSION}"

# ─── Clean if requested ───────────────────────────────────────────────────────
if [[ "$CLEAN" -eq 1 && -d "$BUILD_DIR" ]]; then
    warn "Cleaning previous build directory: ${BUILD_DIR}"
    rm -rf "$BUILD_DIR"
fi

# ─── Configure ────────────────────────────────────────────────────────────────
info "Configuring HybridOctree_Hex..."
info "  Source  : ${SOURCE_DIR}"
info "  Build   : ${BUILD_DIR}"
info "  Install : ${INSTALL_DIR}"
info "  Type    : ${BUILD_TYPE}"
info "  Generator: ${GENERATOR}"

mkdir -p "$BUILD_DIR"

# Detect optional Ninja generator
if [[ "$GENERATOR" == "Ninja" ]]; then
    check_tool ninja "Install ninja (apt install ninja-build)"
fi

cmake \
    -S "${SOURCE_DIR}" \
    -B "${BUILD_DIR}" \
    -G "${GENERATOR}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_DIR}" \
    -DCMAKE_CXX_STANDARD=17 \
    -DCMAKE_CXX_FLAGS="-Wall -Wextra -O3 -march=native -ffast-math" \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# ─── Build ────────────────────────────────────────────────────────────────────
info "Building with ${JOBS} parallel jobs..."
cmake --build "${BUILD_DIR}" --config "${BUILD_TYPE}" --parallel "${JOBS}"

# ─── Verify ───────────────────────────────────────────────────────────────────
BINARY="${BUILD_DIR}/HexGen"
if [[ ! -f "$BINARY" ]]; then
    # Some generators put it in a sub-folder
    BINARY="${BUILD_DIR}/${BUILD_TYPE}/HexGen"
fi
if [[ ! -f "$BINARY" ]]; then
    error "Build succeeded but binary not found. Check the build output above."
fi

info "Build complete: ${BINARY}"
info "Run: cd <working-dir> && ${BINARY}"
info "Expected working directory must contain 'model.raw' (the triangular surface mesh)"
echo ""
info "Optional install step:"
info "  cmake --install ${BUILD_DIR} --config ${BUILD_TYPE}"
