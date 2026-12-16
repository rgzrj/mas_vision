# mas_vision

Linux装甲板与打符视觉。实机通过电控mode选择armor/buff，自瞄在唯一视觉线程启动时创建一次，打符由config/executor.yaml的enable_buff决定是否初始化。

## 环境准备与编译

要求 Linux、GCC >= 13、CMake >= 3.22，项目使用 C++23，不需要 ROS。Ubuntu 24.04 可直接使用系统 GCC 13；Jetson 也需准备满足版本要求的编译器及对应 JetPack 的 CUDA/TensorRT。

基础工具与系统开发库首次安装一次：

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config unzip xz-utils curl python3-venv python3-pip \
  libavcodec-dev libavformat-dev libavutil-dev libswscale-dev libjpeg-dev libpng-dev libtiff-dev \
  libx11-dev libxext-dev libxrandr-dev libxcursor-dev libxi-dev

bash environment/prepare_linux.sh
bash build_linux.sh
source "${XDG_DATA_HOME:-$HOME/.local/share}/mas-vision/linux.env"
./build/mas_vision
```

准备脚本自动识别机型和架构：Jetson 使用 aarch64 包及 TensorRT，Intel/AMD 使用 x86_64 包及 OpenVINO；其他 aarch64 机器使用 ARM 包及 OpenVINO。`build_linux.sh` 自动沿用识别结果，不必再手写架构或后端参数。

已有海康 SDK、OpenCV/SDL 等库会优先复用；缺失时先使用工程内本地包。海康 SDK 已有头文件和对应架构库时直接跳过，没有才解压；连本地 SDK 包也没有时，才下载该架构的固定版本并校验 SHA256。OpenCV 等随包提供的是源码，缺少已编译库时仍须编译，不能仅靠解压完成。

依赖源码包位于 `environment/sources` 和 `environment/archives`；海康 SDK 按架构放在 `environment/vendor`；OpenVINO 的 Python 3.10/3.12 wheel 按架构放在 `environment/wheels`。SDK 安装到 `/opt/MVS`，其余依赖的解压源码、构建缓存和安装结果放在 `${XDG_DATA_HOME:-$HOME/.local/share}/mas-vision/dependencies`，不在工程根目录创建依赖目录。现有源码不会被覆盖，重复执行会复用已有内容；已有非空但不完整或架构不匹配的 `/opt/MVS` 会报错，不自动覆盖。

海康包来自 [公开镜像的固定 Release](https://github.com/Alliance-Algorithm/hik-mvs/releases/tag/v5.0.0-20260421)，使用原始 SDK 载荷，不使用裁剪后的 AppImage；已核对镜像 SHA256，未取得厂商签名校验。来源与摘要记录在 `environment/downloaded_packages.json`、`wheel_packages.json` 和 `packages.sha256`，其余版本见 [依赖清单](environment/README.md)。

准备脚本在安装缺失的 `/opt/MVS`、更新 SDK 全局日志配置时按需使用 sudo，不注册系统服务、不改 udev、不安装内核或显卡驱动。Jetson 的 CUDA/TensorRT 必须匹配目标 JetPack；相机 USB 权限、GigE 网络及必要驱动仍需在实机配置。`bash environment/prepare_linux.sh --extract-only` 跳过依赖编译和 Python 安装，仍会按需安装 SDK 和日志配置；普通 NVIDIA 主机可用 `--tensorrt` 显式选择 TensorRT。

环境文件保存在 `${XDG_DATA_HOME:-$HOME/.local/share}/mas-vision/linux.env`，只适用于生成它的本机路径，不随交付包复制。直接运行程序、手动执行 cmake 或独立构建前先加载此文件；`build_linux.sh` 和自启动脚本自动加载。手动构建主程序时传 `-DMVS_ROOT="$MVS_ROOT" -DYOLO_RUNTIME="$YOLO_RUNTIME"`；自定义路径/已有安装可以通过 CMake `-D` 参数覆盖。首次切换旧 OpenVINO 缓存时用 `cmake -S . -B build -U OpenVINO_DIR` 重新发现环境。

OpenCV >= 4.5；本地包版本为 4.6.0。OpenVINO 固定 2026.4.1，安装到 `${XDG_DATA_HOME:-$HOME/.local/share}/mas-vision/venv`，无需反复激活；匹配的离线 wheel 使用 `--no-index`，其他 Python 版本会提示后走在线安装。海康 x86_64 库目录为 `lib/64`，aarch64 为 `lib/aarch64`，工程需要 SDK 提供 `MV_CC_Initialize/Finalize`。

日常更新代码后直接执行 `CC=gcc-13 CXX=g++-13 bash build_linux.sh`，保留 `build` 做增量构建；删除它会重新编译 Arrow、Rerun 等依赖。并行数可通过 `CMAKE_BUILD_PARALLEL_LEVEL` 调整，内存不足时可设为 4。迁移依赖位置时先执行一次 `CC=gcc-13 CXX=g++-13 bash environment/prepare_linux.sh`，准备缺失库；构建脚本会刷新依赖查找缓存，无需删除整个 `build`。`--extract-only` 仅适用于不需要补编依赖的情况。

无日志句柄不能覆盖 SDK 初始化、枚举等全局日志。准备脚本将 `environment/mvs/LogServer.ini` 安装到 `/var/log/MVS/MvSdkLog/LogServer.ini`，写入日志等级 `0`（off），不启动或停止厂商日志服务；实机 trace 表明 SDK 读取配置后仍会创建目录和文件。实机默认启动时，在相机初始化前将工作目录设为本次 `output/live/时间/`，使 `MvSdkLog` 归入运行输出；配置、模型和应用日志使用明确路径，从源码根目录或 build 启动均不影响资源定位。旧源码根目录的 `MvSdkLog` 可在停止程序后删除。标定命令和独立录制、工具入口的工作目录行为不在此调整范围。

## 运行

```bash
./build/mas_vision
./build/mas_vision calibrate_camera
./build/mas_vision calibrate_handeye
./build/mas_vision_record config/record.yaml
./build/mas_vision_replay config/replay.yaml
python3 tools/check_pairs.py /path/to/session
```

比赛和调试使用同一份程序，各模块debug决定是否提交显示；全关时不创建显示会话，日志照常输出。在executor.yaml的display.backend选择sdl/rerun。SDL各模块独立窗口，Rerun共用显示出口。没有dev版本或run/read/export子命令。

程序默认从项目config读取固定配置；相机由 Camera::create 读取设置，串口和各算法模块仍按配置路径构造。录制/回放支持传入对应配置文件，回放优先使用session快照。

- [环境准备与编译](#环境准备与编译)
- [应用职责](apps/README.md)
- [采集说明](apps/record/README.md)
- [回放和配对检查](apps/replay/README.md)
- [接入边界与并发约束](docs/INTEGRATION_20261113.md)
- [配置目录](config/README.md)

相机通过 camera.backend 选择 hik/usb，海康使用真实 Hikrobot MVS SDK。mode 0/1装甲板，2/3小符，4/5大符。相机内参、IMU到云台关系和时序必须由实机标定；普通视频或照片不能验收动态预测精度。

output保存live、record、replay和profiling；tests只保存测试代码与固定素材。rm为训练/标注工具工作区，不参与生产构建。

## 串口与自启动脚本

```bash
bash setup_serial_device.sh
bash mas_auto_start.sh
```

`setup_serial_device.sh` 交互选择 PCCOMM-AIM 串口并创建 udev 固定名称，建议与 `config/serial_config.yaml` 一致使用 `/dev/mascdc`，会调用 sudo，完成后按提示重新插拔或登录。不要与导航设备同名。`mas_auto_start.sh` 通过 GNOME Terminal 启动本工程的 `build/mas_vision`，自动读取用户目录中的 `mas-vision/linux.env`；不自动注册开机服务，看门狗循环保持原脚本的注释状态。

## 独立构建与验证

```bash
source "${XDG_DATA_HOME:-$HOME/.local/share}/mas-vision/linux.env"
cmake -S apps/record -B build-record -DMVS_ROOT="$MVS_ROOT"
cmake --build build-record -j4
cmake -S apps/replay -B build-replay -DYOLO_RUNTIME="$YOLO_RUNTIME"
cmake --build build-replay -j4

cmake --preset dev -DMVS_ROOT="$MVS_ROOT" -DYOLO_RUNTIME="$YOLO_RUNTIME"
cmake --build --preset dev -j4
ctest --preset dev
```

查看或筛选已登记的测试时，可在仓库根目录运行以下命令。

```bash
ctest --preset dev -N
ctest --preset dev -L unit
ctest --preset dev -L integration
ctest --preset dev -LE "hardware|display"
```

[测试分类](tests/README.md)按执行条件筛选，不改变编译依赖。公共目标为 `vision_options`、`rm_display` 和 `rm_io`。显示和录制配置使用模块自己的默认值，显式填写的非法参数将报告配置路径及字段。详见[公共显示](rm_utils/display/README.md)和[媒体读写](rm_utils/io/README.md)。

独立录制不需要推理后端；独立回放不需要海康或串口 SDK。release 预设输出 `build`，dev 输出 `build-dev`；旧生成器、编译器和架构变更使用新的构建目录，不复制 Windows 缓存或其他机器的虚拟环境。需要严格警告可向 `build_linux.sh` 传入 `-DVISION_WARNINGS_AS_ERRORS=ON`。

自瞄同步 `process(frame)`，打符异步 `submit(frame)` / `poll()`；模式和曝光时间随帧保存，旧 epoch 结果丢弃。姿态池单写多读，等待后点预算 5ms，实际延迟受系统调度影响。`executor.yaml` 控制能力开关、可选运行时长与显示，指令有效期由 `VisionCommand` 统一管理。

OpenCV 在各入口固定单线程；OpenVINO 的 CPU 推理线程由其 YAML 配置控制。CPU/GPU 实际耗时、帧龄和温度须在目标机测量。测速工具见 [tools](tools/README.md) 和 [性能说明](docs/PERFORMANCE.md)，YOLO/Orin 部署见 [检测后端说明](auto_buff/buff_detect/yolo/README.md)。

SDL 只负责实时窗口，Rerun 还可记录曲线和 RRD；使用 Viewer 时另装与随包 SDK 匹配的 Rerun Viewer。关闭窗口不等于停用算法。主机测试、替身回归不等于 Linux 完整构建和实机验收；部署仍需检查内参、手眼、IMU 时间与串口协议，照片或无配对 IMU 的普通视频不能验收动态预测。
