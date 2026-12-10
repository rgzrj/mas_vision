# 依赖管理

| 位置 | 管理规则 |
|---|---|
| `third_party/` | 随 Git 维护的固定依赖源码、SDK 和项目适配代码，更新时保留来源与许可证。 |
| `${XDG_DATA_HOME:-$HOME/.local/share}/mas-vision/` | 本机依赖源码、构建结果、Python 环境与环境文件；工程更新不删除这些内容。 |
| `environment/` | 依赖准备脚本及离线源码归档，记录版本、来源和恢复方法。 |

新增依赖先复用系统包或已有 CMake 目标。需要随工程维护的代码放入 `third_party/`，本机解压源码、构建和安装结果放入用户目录的 `mas-vision/dependencies`，并在本文件记录获取方式；海康 SDK 放在 `/opt/MVS`。

`third_party/mas_log` 是项目自有日志封装。`rm_utils` 的四个目标分别管理算法、录制回放、显示和 UDP 诊断，公开接口使用的依赖设为 `PUBLIC`，实现依赖设为 `PRIVATE`。

## 版本与来源

| 依赖 | 版本与来源 | 准备方式 |
|---|---|---|
| Eigen / yaml-cpp / spdlog | 随工程提供 `sources/` 源码归档，版本为 3.4.0 / 0.8.0 / 1.14.1。 | 由准备脚本解压，或使用系统开发包。 |
| Arrow / xsimd / mimalloc / Boost | 随工程提供 `archives/` 源码归档，版本为 18.0.0 / 13.0.0 / 2.0.6 / 1.81.0。 | CMake 自动使用本地归档，下载地址覆盖方式见下文。 |
| Rerun / Tracy | 随仓库提供 SDK 与源码，版本和许可证见 `third_party/rerun/sdk/rerun_cpp_sdk/`、`third_party/tracy/`。 | 获取完整仓库，按上游版本更新对应目录。 |
| OpenCV / SDL2 / nlohmann-json | `sources/` 包含 4.6.0 / 2.30.9 / 3.11.3 源码，以及 OpenCV 的 ADE、Intel64 IPPICV 下载缓存。 | 优先复用系统 OpenCV/SDL；缺失时由 `prepare_linux.sh` 编译到用户目录的 `mas-vision/dependencies/install`。 |
| OpenVINO | 固定 2026.4.1；`wheels/{x86_64,aarch64}/{cp310,cp312}` 保存配套 numpy 2.2.6、telemetry 2026.5.1。 | 匹配的 Python 3.10/3.12 使用本地 wheel；其他 Python 版本由旧在线流程安装并明确提示。 |
| MVS | `vendor/{x86_64,aarch64}` 包含 MVS 5.0.0 发布包内的原始 SDK 载荷。 | 按需使用 sudo 解压到 `/opt/MVS`；`mvs/LogServer.ini` 用于关闭 SDK 全局文件日志，不执行厂商系统安装脚本。 |
| TensorRT / CUDA | 必须匹配目标 JetPack / NVIDIA 驱动，未提供跨系统通用安装包。 | 使用目标机环境，Jetson 自动选择 TensorRT；其他机器按需传 `--tensorrt`。 |

系统包和显式 SDK 路径可使用部署机已安装的版本。CMake 对 yaml-cpp、spdlog 复用用户目录中已准备的源码，否则查找已安装的包；Eigen 优先查找已安装的 CMake 包，再查找同一用户目录中的源码头文件。实机、独立录制与独立回放共用此规则。

## 使用说明

机型识别、检查已有库、按需解压/下载、构建和串口设置统一见 [根目录 README](../README.md#环境准备与编译)。

海康载荷来自 [非官方镜像固定 Release](https://github.com/Alliance-Algorithm/hik-mvs/releases/tag/v5.0.0-20260421)，不是裁剪过的 AppImage。下载值已与 GitHub Release digest 比对，未获得厂商签名校验；随包厂商声明保留在 SDK 的 license 目录中。来源见 downloaded_packages.json、wheel_packages.json，归档摘要见 packages.sha256。
