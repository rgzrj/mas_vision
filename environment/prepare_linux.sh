#!/usr/bin/env bash
set -euo pipefail

# 仅在目标 Linux 机器准备；安装 SDK、关闭其文件日志时按需使用 sudo，不改驱动或系统服务。
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
extract_only=false
runtime=AUTO
for option in "$@"; do
    case "$option" in
        --extract-only) extract_only=true ;;
        --tensorrt) runtime=TENSORRT ;;
        --help)
            printf '%s\n' 'Usage: bash environment/prepare_linux.sh [--extract-only] [--tensorrt]'
            exit 0 ;;
        *) printf 'Unknown option: %s\n' "$option" >&2; exit 1 ;;
    esac
done
if [ "$(uname -s)" != Linux ]; then
    printf '%s\n' 'Run preparation on the target Linux machine.' >&2
    exit 1
fi
case "$(uname -m)" in
    x86_64|amd64) arch=x86_64; mvs_lib=64 ;;
    aarch64|arm64) arch=aarch64; mvs_lib=aarch64 ;;
    *) printf 'Unsupported architecture: %s\n' "$(uname -m)" >&2; exit 1 ;;
esac
model="$(cat /proc/device-tree/model 2>/dev/null | tr -d '\0' || true)"
if [ -f /etc/nv_tegra_release ] || [[ "$model" == *Jetson* ]]; then
    test "$arch" = aarch64 || { printf '%s\n' 'Jetson requires aarch64 packages.' >&2; exit 1; }
    machine=Jetson
    if [ "$runtime" = AUTO ]; then runtime=TENSORRT; fi
else
    machine="$arch"
    if [ "$runtime" = AUTO ]; then runtime=OPENVINO; fi
fi
printf 'Machine: %s; architecture: %s; runtime: %s\n' "$machine" "$arch" "$runtime"
for command in sha256sum unzip tar; do
    command -v "$command" >/dev/null || { printf 'Missing command: %s\n' "$command" >&2; exit 1; }
done
verify_package() {
    local relative="$1" file="${2:-$root/$1}" digest
    digest="$(awk -v path="$relative" '$2 == path {print $1}' "$root/environment/packages.sha256")"
    [ "${#digest}" -eq 64 ] || { printf 'Missing SHA256: %s\n' "$relative" >&2; exit 1; }
    printf '%s  %s\n' "$digest" "$file" | sha256sum --check -
}
data_home="${XDG_DATA_HOME:-${HOME:?HOME is not set}/.local/share}"
dependencies="$data_home/mas-vision/dependencies"
sources="$dependencies/sources"
env_file="$data_home/mas-vision/linux.env"
mkdir -p "$sources"
prefix="$dependencies/install"
system_package() {
    command -v pkg-config >/dev/null && pkg-config --exists "$1"
}
ensure_zip() {
    if [ -f "$sources/$2/CMakeLists.txt" ]; then return; fi
    verify_package "environment/sources/$1"
    unzip -q -n "$root/environment/sources/$1" -d "$sources"
}
system_package eigen3 || ensure_zip eigen-3.4.0.zip eigen-3.4.0
system_package yaml-cpp || ensure_zip yaml-cpp-0.8.0.zip yaml-cpp/yaml-cpp-0.8.0
system_package spdlog || ensure_zip spdlog-1.14.1.zip spdlog/spdlog-1.14.1
need_opencv=true
if { command -v pkg-config >/dev/null && pkg-config --atleast-version=4.5 opencv4; } || [ -f "$prefix/lib/cmake/opencv4/OpenCVConfig.cmake" ]; then
    need_opencv=false
else
    ensure_zip opencv-4.6.0.zip opencv-4.6.0
fi
if ! system_package sdl2 && [ ! -f "$prefix/lib/cmake/SDL2/SDL2Config.cmake" ] && [ ! -d "$sources/SDL2-2.30.9" ]; then
    verify_package environment/sources/SDL2-2.30.9.tar.gz
    tar -xzf "$root/environment/sources/SDL2-2.30.9.tar.gz" -C "$sources"
fi
if ! system_package nlohmann_json && [ ! -f "$prefix/share/cmake/nlohmann_json/nlohmann_jsonConfig.cmake" ] && [ ! -d "$sources/json" ]; then
    verify_package environment/sources/json-3.11.3.tar.xz
    tar -xJf "$root/environment/sources/json-3.11.3.tar.xz" -C "$sources"
fi
# OpenCV 下载缓存的目录布局由上游文件的 MD5 命名规则决定。
if "$need_opencv"; then
    mkdir -p "$dependencies/opencv-cache/ippicv" "$dependencies/opencv-cache/ade"
    verify_package environment/sources/7421de0095c7a39162ae13a6098782f9-ippicv_2020_lnx_intel64_20191018_general.tgz
    verify_package environment/sources/b624b995ec9c439cbc2e9e6ee940d3a2-v0.1.1f.zip
    cp -n "$root/environment/sources/7421de0095c7a39162ae13a6098782f9-ippicv_2020_lnx_intel64_20191018_general.tgz" "$dependencies/opencv-cache/ippicv/"
    cp -n "$root/environment/sources/b624b995ec9c439cbc2e9e6ee940d3a2-v0.1.1f.zip" "$dependencies/opencv-cache/ade/"
fi

mvs_root="/opt/MVS"
privilege=()
if [ "$(id -u)" -ne 0 ]; then privilege=(sudo); fi
if [ ! -f "$mvs_root/include/MvCameraControl.h" ] || [ ! -f "$mvs_root/lib/$mvs_lib/libMvCameraControl.so" ]; then
    if [ -d "$mvs_root" ] && [ -n "$(find "$mvs_root" -mindepth 1 -maxdepth 1 -print -quit)" ]; then
        printf 'Existing %s is incomplete or does not match %s; it will not be overwritten.\n' "$mvs_root" "$arch" >&2
        exit 1
    fi
    archive="environment/vendor/$arch/mvs-sdk-$arch.tar.gz"
    if [ ! -f "$root/$archive" ]; then
        command -v curl >/dev/null || { printf '%s\n' 'Install curl to download the missing SDK.' >&2; exit 1; }
        mkdir -p "$root/environment/vendor/$arch"
        curl --fail --location --retry 2 --connect-timeout 20 --max-time 600 \
            "https://github.com/Alliance-Algorithm/hik-mvs/releases/download/v5.0.0-20260421/mvs-sdk-$arch.tar.gz" \
            --output "$root/$archive.part"
        verify_package "$archive" "$root/$archive.part"
        mv -- "$root/$archive.part" "$root/$archive"
    fi
    verify_package "$archive"
    if [ "$(id -u)" -ne 0 ]; then
        command -v sudo >/dev/null || { printf '%s\n' 'sudo is required to install /opt/MVS.' >&2; exit 1; }
    fi
    "${privilege[@]}" mkdir -p "$mvs_root"
    "${privilege[@]}" tar --no-same-owner -xzf "$root/$archive" -C "$mvs_root"
fi
test -f "$mvs_root/lib/$mvs_lib/libMvCameraControl.so"
# 初始化及枚举也会写 SDK 日志，仅使用无日志句柄不足以覆盖这些路径。
log_config="/var/log/MVS/MvSdkLog/LogServer.ini"
if ! cmp -s "$root/environment/mvs/LogServer.ini" "$log_config"; then
    "${privilege[@]}" install -D -m 644 "$root/environment/mvs/LogServer.ini" "$log_config"
fi
printf '%s\n' 'MVS SDK file logging: off (takes effect after restarting the application).'
# 使用 printf %q 保留带空格的工程路径；只由用户显式执行的脚本生成此文件。
printf 'export MVS_ROOT=%q\nexport CMAKE_PREFIX_PATH=%q${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}\n' \
    "$mvs_root" "$prefix" > "$env_file"
printf 'export LD_LIBRARY_PATH=%q${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}\n' \
    "$mvs_root/lib/$mvs_lib:$mvs_root/lib/$mvs_lib/ThirdParty:$prefix/lib:$prefix/lib64" >> "$env_file"
printf 'export YOLO_RUNTIME=%q\n' "$runtime" >> "$env_file"
printf 'Prepared sources and MVS (%s). Environment: %s\n' "$arch" "$env_file"
if "$extract_only"; then exit 0; fi

for command in cmake make pkg-config c++; do
    command -v "$command" >/dev/null || { printf 'Missing build tool: %s (see README.md)\n' "$command" >&2; exit 1; }
done
jobs="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
source "$env_file"
build_dependency() {
    local name="$1" source_dir="$2"
    shift 2
    cmake -S "$source_dir" -B "$dependencies/build-$name" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$prefix" "$@"
    cmake --build "$dependencies/build-$name" --parallel "$jobs"
    cmake --install "$dependencies/build-$name"
}
if "$need_opencv"; then
    # 必须保留媒体输入能力，缺少系统编解码开发库时明确停止。
    pkg-config --exists libavcodec libavformat libavutil libswscale || {
        printf '%s\n' 'Install libavcodec-dev libavformat-dev libavutil-dev libswscale-dev, then retry.' >&2
        exit 1
    }
    build_dependency opencv "$sources/opencv-4.6.0" \
        -DOPENCV_DOWNLOAD_PATH="$dependencies/opencv-cache" \
        -DBUILD_LIST=core,imgproc,imgcodecs,videoio,calib3d,dnn,ml \
        -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_opencv_python3=OFF -DBUILD_opencv_python2=OFF \
        -DWITH_FFMPEG=ON -DWITH_GTK=OFF -DWITH_QT=OFF
fi
if ! pkg-config --exists sdl2 && [ ! -f "$prefix/lib/cmake/SDL2/SDL2Config.cmake" ]; then
    pkg-config --exists x11 xext xrandr xcursor xi || {
        printf '%s\n' 'Install libx11-dev libxext-dev libxrandr-dev libxcursor-dev libxi-dev for SDL windows, then retry.' >&2
        exit 1
    }
    build_dependency sdl2 "$sources/SDL2-2.30.9" -DSDL_TEST=OFF -DSDL_TESTS=OFF
fi
if ! system_package nlohmann_json && [ ! -f "$prefix/share/cmake/nlohmann_json/nlohmann_jsonConfig.cmake" ]; then
    build_dependency json "$sources/json" -DJSON_BuildTests=OFF
fi
if [ "$runtime" = OPENVINO ]; then
    bash "$root/environment/setup_linux.sh"
else
    printf '%s\n' 'TensorRT/CUDA must already match the target JetPack. Build with -DYOLO_RUNTIME=TENSORRT.'
fi
printf '%s\n' 'Dependencies prepared. Build: bash build_linux.sh'
printf '%s\n' 'Camera USB permissions/GigE configuration and GPU drivers still require target-device setup.'
