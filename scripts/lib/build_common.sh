#!/usr/bin/env bash
# Shared by source-build entry points. This file does not source ROS or mutate
# the caller's installation; each script chooses its own build/prefix paths.

go2_build_jobs() {
  local jobs="${GO2_BUILD_JOBS:-}" cores memory_kib memory_jobs
  if [[ -n "$jobs" ]]; then
    if [[ ! "$jobs" =~ ^[1-9][0-9]*$ ]]; then
      echo "错误：GO2_BUILD_JOBS 必须是正整数。" >&2
      return 1
    fi
    printf '%s\n' "$jobs"
    return
  fi
  cores="$(getconf _NPROCESSORS_ONLN 2>/dev/null || printf '1')"
  memory_kib="$(awk '/^MemAvailable:/ {print $2}' /proc/meminfo 2>/dev/null || true)"
  jobs="$cores"
  (( jobs > 4 )) && jobs=4
  if [[ "$memory_kib" =~ ^[0-9]+$ ]]; then
    # PCL/Eigen translation units can consume several GiB each. Sequential
    # colcon execution plus this cap avoids multiplying package/build workers.
    memory_jobs=$((memory_kib / (3 * 1024 * 1024)))
    (( memory_jobs < 1 )) && memory_jobs=1
    (( jobs > memory_jobs )) && jobs="$memory_jobs"
  fi
  printf '%s\n' "$jobs"
}

go2_assert_elf_arch() {
  local artifact="$1" machine arch
  [[ -f "$artifact" ]] || { echo "缺少构建产物：$artifact" >&2; return 1; }
  machine="$(LC_ALL=C readelf -h "$artifact" 2>/dev/null | sed -n 's/.*Machine: *//p')"
  arch="$(uname -m)"
  case "$arch:$machine" in
    x86_64:*X86-64*|aarch64:*AArch64*|arm64:*AArch64*) return 0 ;;
  esac
  echo "错误：构建产物与本机架构不符：$artifact ($machine；本机 $arch)。" >&2
  echo "请使用独立的依赖构建目录重新编译，勿复制其他机器的 .deps/install/build。" >&2
  return 1
}

go2_assert_source_revision() {
  local source_dir="$1" expected="$2" actual=""
  if [[ -f "$source_dir/UPSTREAM_REVISION" ]]; then
    IFS= read -r actual < "$source_dir/UPSTREAM_REVISION"
  elif [[ -d "$source_dir/.git" ]]; then
    actual="$(git -C "$source_dir" rev-parse HEAD)"
  else
    echo "错误：固定依赖缺少 UPSTREAM_REVISION 或 Git 提交：$source_dir" >&2
    return 1
  fi
  [[ "$actual" == "$expected" ]] || {
    echo "错误：依赖版本不符：$source_dir；期望 $expected，实际 $actual" >&2
    return 1
  }
}
