#!/usr/bin/env bash
# Native libraries and the code-generation tool used by the Pixi environment.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "${1:-}" != "--configure" ]]; then
    exec pixi run setup
fi

version=v0.6.2
commit=87c18f18fbcbf86527eb264de4898fb735f7929b
a="$PWD/.deps/acados-$version"
if [[ ! -d "$a/.git" ]]; then
    git clone --depth 1 --branch "$version" https://github.com/acados/acados.git "$a"
fi
if [[ $(git -C "$a" rev-parse HEAD) != "$commit" ]]; then
    echo "Expected acados $commit in $a" >&2
    exit 1
fi

# Use portable kernels on Linux and the optimized BLASFEO target on Apple Silicon.
target=GENERIC
case "$(uname -s)-$(uname -m)" in
    Linux-x86_64)
        platform=linux-amd64
        digest=64a0a0f8d85be0b92234231fd1a9ff50c9d8f13d6208063707e56c9354a976d3 ;;
    Linux-aarch64|Linux-arm64)
        platform=linux-arm64
        digest=17db270e2f21f25bfb994d0eaea9e0481f3c2dd081030f959c254b8862df4453 ;;
    Darwin-x86_64)
        platform=osx-amd64
        digest=86a6e6b9d254912094a39201b110a56cbc0ec05c657b131824c1fb7146c921e6 ;;
    Darwin-arm64)
        platform=osx-arm64
        digest=ca871f6a32f10d2bebd27997b37cf8bfa22c4f272ad751ede86707e17d039c17
        target=ARMV8A_APPLE_M1 ;;
    *) echo "Unsupported system: $(uname -sm)" >&2; exit 1 ;;
esac

if [[ ! -f "$a/build/.installed-$platform" || ! -f "$a/include/acados_c/ocp_nlp_interface.h" ]]; then
    git -C "$a" submodule update --init --depth 1 --jobs 2 external/blasfeo external/hpipm
    cmake -S "$a" -B "$a/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$a" -DCMAKE_INSTALL_RPATH="$a/lib" \
        -DBLASFEO_TARGET="$target" -DACADOS_SILENT=ON
    if [[ "$target" == ARMV8A_APPLE_M1 ]]; then
        # The armv8a pivot kernel includes this generated header relative to the source.
        cmake -E copy_if_different "$a/build/external/blasfeo/include/blasfeo_target.h" \
            "$a/external/blasfeo/include/blasfeo_target.h"
    fi
    cmake --build "$a/build" --target install --parallel 4
    touch "$a/build/.installed-$platform"
fi

renderer="$a/bin/t_renderer"
if [[ ! -x "$renderer" ]] || [[ $(cmake -E sha256sum "$renderer") != "$digest "* ]]; then
    mkdir -p "$a/bin"
    tmp=$(mktemp "$a/bin/renderer.XXXXXXXX")
    trap 'rm -f "$tmp"' EXIT
    curl -fsSL --retry 3 "https://github.com/acados/tera_renderer/releases/download/v0.2.1/t_renderer-v0.2.1-$platform" -o "$tmp"
    if [[ $(cmake -E sha256sum "$tmp") != "$digest "* ]]; then
        echo "Invalid renderer checksum for $platform" >&2
        exit 1
    fi
    chmod +x "$tmp"
    mv "$tmp" "$renderer"
fi

# CMake tracks the generator and model inputs for subsequent Ninja builds.
if [[ ! -f build/pixi/build.ninja || scripts/bootstrap.sh -nt build/pixi/build.ninja || pixi.lock -nt build/pixi/build.ninja ]]; then
    cmake -S . -B build/pixi -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DACADOS="$a" -DPython3_EXECUTABLE="$CONDA_PREFIX/bin/python"
fi
