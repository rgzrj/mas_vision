#!/usr/bin/env bash
set -eu
if [ "$(uname -s)" != "Linux" ]; then
  printf '%s\n' 'mas_vision now targets Linux only; run this script on Ubuntu.' >&2
  exit 1
fi
project_root="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
data_home="${XDG_DATA_HOME:-${HOME:?HOME is not set}/.local/share}"
if [ -f "$data_home/mas-vision/linux.env" ]; then
  source "$data_home/mas-vision/linux.env"
  # 迁移依赖位置后刷新查找结果，保留已经编译的目标；显式参数仍可覆盖。
  set -- -UMVS_INCLUDE_DIR -UMVS_LIBRARY -UBUFF_EIGEN_INCLUDE -UEigen3_DIR \
    -Uyaml-cpp_DIR -Uspdlog_DIR -UOpenCV_DIR -USDL2_DIR -Unlohmann_json_DIR \
    "-DMVS_ROOT=$MVS_ROOT" "$@"
  if [ -n "${YOLO_RUNTIME:-}" ]; then set -- "-DYOLO_RUNTIME=$YOLO_RUNTIME" "$@"; fi
fi
cmake -S "$project_root" -B "$project_root/build" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "$@"
cmake --build "$project_root/build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-8}"
