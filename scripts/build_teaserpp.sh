#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/build_common.sh"
TEASER_COMMIT="52a9c52ee7d4c838c5e8a75458c33178be5bfb70"
TEASER_ARCHIVE_SHA256="dc9ec391613b470b175267ca60c95099e74af818be3586cbb98ecd32cf806d59"
TEASER_DEPS_ROOT="${TEASER_DEPS_ROOT:-$PROJECT_ROOT/.deps}"
TEASER_DOWNLOAD_DIR="$TEASER_DEPS_ROOT/downloads"
TEASER_ARCHIVE="$TEASER_DOWNLOAD_DIR/teaserpp-$TEASER_COMMIT.tar.gz"
TEASER_SOURCE="$TEASER_DEPS_ROOT/teaserpp-src-$TEASER_COMMIT"
TEASER_BUILD="$TEASER_DEPS_ROOT/teaserpp-build-$TEASER_COMMIT"
TEASER_PREFIX="${TEASERPP_PREFIX:-$TEASER_DEPS_ROOT/teaserpp}"
TEASER_CONFIG="$TEASER_PREFIX/lib/cmake/teaserpp/teaserppConfig.cmake"
TEASER_JOBS="${TEASER_BUILD_JOBS:-$(go2_build_jobs)}"
if [[ ! "$TEASER_JOBS" =~ ^[1-9][0-9]*$ ]]; then
  echo "错误：TEASER_BUILD_JOBS 必须是正整数。" >&2
  exit 1
fi

# Release packages contain source trees only. In particular no previous
# machine's compiler cache, library, Git metadata or absolute paths are needed.
TEASER_VENDOR="${TEASERPP_SOURCE_DIR:-$PROJECT_ROOT/third_party/teaserpp}"
if [[ -f "$TEASER_VENDOR/CMakeLists.txt" ]]; then
  go2_assert_source_revision "$TEASER_VENDOR" "$TEASER_COMMIT"
  TEASER_SOURCE="$TEASER_VENDOR"
fi

if [[ -f "$TEASER_CONFIG" ]]; then
  go2_assert_elf_arch "$TEASER_PREFIX/lib/libteaser_registration.so"
  echo "TEASER++ 已安装：$TEASER_PREFIX"
  exit 0
fi

mkdir -p "$TEASER_DOWNLOAD_DIR" "$TEASER_SOURCE" "$TEASER_BUILD" "$TEASER_PREFIX"

if [[ "$TEASER_SOURCE" != "$TEASER_VENDOR" && ! -f "$TEASER_ARCHIVE" ]]; then
  echo "下载固定版本 TEASER++：$TEASER_COMMIT"
  curl -fL --retry 3 --connect-timeout 15 --max-time 600 \
    "https://codeload.github.com/MIT-SPARK/TEASER-plusplus/tar.gz/$TEASER_COMMIT" \
    -o "$TEASER_ARCHIVE"
fi

if [[ "$TEASER_SOURCE" != "$TEASER_VENDOR" ]]; then
  echo "$TEASER_ARCHIVE_SHA256  $TEASER_ARCHIVE" | sha256sum --check --status || {
    echo "错误：TEASER++ 下载文件校验失败：$TEASER_ARCHIVE" >&2
    exit 1
  }
  if [[ ! -f "$TEASER_SOURCE/CMakeLists.txt" ]]; then
    tar -xzf "$TEASER_ARCHIVE" --strip-components=1 -C "$TEASER_SOURCE"
  fi
fi

FETCH_ARGS=()
VENDOR_DEPS="${TEASERPP_VENDOR_DEPS_DIR:-$PROJECT_ROOT/third_party/teaserpp_deps}"
if [[ -d "$VENDOR_DEPS" ]]; then
  for DEP in pmc tinyply spectra; do
    if [[ ! -d "$VENDOR_DEPS/$DEP" ]]; then
      echo "错误：TEASER++ 离线依赖不完整：$VENDOR_DEPS/$DEP" >&2
      exit 1
    fi
    case "$DEP" in
      pmc) DEP_COMMIT=a2dfd612a501bca83c47206255dbbff619481f97 ;;
      tinyply) DEP_COMMIT=4495bb5757346f60f9910b8fcf848c878a8d54aa ;;
      spectra) DEP_COMMIT=5c4fb1de050847988faaaaa50f60e7d3d5f16143 ;;
    esac
    go2_assert_source_revision "$VENDOR_DEPS/$DEP" "$DEP_COMMIT"
    DEP_UPPER="${DEP^^}"
    FETCH_ARGS+=("-DFETCHCONTENT_SOURCE_DIR_$DEP_UPPER=$VENDOR_DEPS/$DEP")
  done
  FETCH_ARGS+=(-DFETCHCONTENT_FULLY_DISCONNECTED=ON)
else
  echo "未发现 TEASER++ 离线子依赖，CMake 首次配置需访问 GitHub。"
fi

cmake -S "$TEASER_SOURCE" -B "$TEASER_BUILD" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$TEASER_PREFIX" \
  -DCMAKE_INSTALL_LIBDIR=lib \
  -DBUILD_SHARED_LIBS=ON \
  -DBUILD_TEASER_FPFH=OFF \
  -DBUILD_MATLAB_BINDINGS=OFF \
  -DBUILD_PYTHON_BINDINGS=OFF \
  -DBUILD_DOC=OFF \
  -DBUILD_TESTING=OFF \
  -DBUILD_WITH_MARCH_NATIVE=OFF \
  -DENABLE_DIAGNOSTIC_PRINT=OFF \
  "${FETCH_ARGS[@]}"
cmake --build "$TEASER_BUILD" --parallel "$TEASER_JOBS"
cmake --install "$TEASER_BUILD"

if [[ ! -f "$TEASER_CONFIG" ]]; then
  echo "错误：TEASER++ 编译完成但未生成 CMake 配置：$TEASER_CONFIG" >&2
  exit 1
fi
go2_assert_elf_arch "$TEASER_PREFIX/lib/libteaser_registration.so"

echo "TEASER++ 安装完成：$TEASER_PREFIX"
