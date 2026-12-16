# 模块逻辑回归

测试直接调用生产模块，使用固定输入和断言检查结果。需要人工观察的设备诊断、曲线和测速入口见 [tools/README.md](../tools/README.md)。

| 目录 | 被测内容 |
|---|---|
| auto_aim/ | 装甲板检测、位姿、业务绘制与自瞄回放 |
| auto_buff/ | 传统/YOLO 检测、推理队列、位姿、跟踪、预测、火控和调试输出 |
| hardware/ | 包布局、CRC、姿态插值、串口状态、相机工厂和最新帧单槽 |
| runtime/ | 单视觉调度、旧在途请求收取、模式切换、指令与帧有效期和进程级 OpenCV 线程设置 |
| rm_utils/display/ | 显示生命周期、图元、事件、RRD 曲线清理与读回 |
| rm_utils/io/ | 录制参数、失败时的目录检查、时间表刷新与 Linux 写入失败、帧元数据格式与错误输入 |
| rm_utils/plotter_test.cpp | UDP 数据发送与错误恢复 |
| apps/ | 录制/配对读取、回放和播放控制的集成行为 |
| third_party/ | 项目 mas_log 封装的过滤、初始化、并发和退出收尾 |
| cmake/ | SDK 查找规则；Python 可用时登记为 openvino_discovery_test |
| common/ | 断言、临时目录、合成观测和内存串口替代实现 |
| data/ | 固定图片与输入素材 |

## 测试分类

测试文件仍按被测模块归档。标准 C++ 测试通过 `vision_add_test` 声明源文件、依赖和标签，默认超时 60 秒。需要源码根目录时加 `WITH_SOURCE_DIR`。特殊命令、返回码和超时在对应测试旁声明。

| 标签 | 筛选含义 |
|---|---|
| `unit` | 单一契约的独立检查 |
| `integration` | 多个模块、SDK 或应用入口配合 |
| `regression` | 固定输入或可复现的行为断言 |
| `hardware` | 执行依赖真实设备，内存替身不计入 |
| `display` | 涉及 SDL 或 Rerun 后端，包括虚拟窗口和文件录制 |
| `performance` | 为独立性能基准保留，普通功能测试不标记 |

`ctest --preset dev -N -L unit` 仅列出单元测试。去掉 `-N` 执行。仅过滤执行阶段时，配置和编译依然需要相应依赖。可选的 GPU 子检查不影响 CPU 测试的归类。

## 构建与运行

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

`BUILD_TESTING` 与 `BUILD_TOOLS` 分别控制测试和工具。`VISION_GPU_PROFILE_ONLY=ON` 保留 OpenVINO GPU 轻量入口，构建 gpu_live_profile、live_profile_test、yolo_execution_test，CTest 运行后两个执行回归。TensorRT 不接受这个选项。

OpenVINO 下执行 CPU/GPU 生产检测接口检查。TensorRT 下执行通用几何和像素精修回归，engine 检查需要目标设备生成的模型，未传入时返回 77。模型和真实 GPU 依赖应单独准备。

```bash
./build/tensorrt_execution_test output/engines/rune_szu_fp16.engine
python3 tests/rm_utils/display/check_rerun_scalars.py ./build/rerun_scalar_test
python3 tests/cmake/test_openvino_discovery.py
```

`openvino_discovery_test` 使用临时包夹具，覆盖本地/共享环境、显式路径优先级、缓存和缺失依赖；可单独执行 `ctest --test-dir build -R openvino_discovery_test --output-on-failure`。该检查不证明运行库可加载或设备推理成功。

Rerun 的 C++ 程序生成 RRD，Python 脚本读回并检查有限值、NaN/Inf 清理、历史与恢复。配置时 Python 环境支持 `rerun.chunk.RrdReader` 才登记该读回测试，否则显示依赖提示。

固定图片为 data/img/input.png 和 szu_reference.jpg，检测示例配置为 auto_buff/yolo_pose.yaml。人工图片／视频预览使用 `buff_preview config.yaml`，`buff_detect_test` 只运行固定输入自检。

测试构建仍需要工程的 Linux 依赖。测试按模块访问模型和显示后端，硬件逻辑回归使用内存传输，真实相机和串口诊断由 tools 入口执行。默认超时 60 秒，vision_runtime_test 为 20 秒，Plotter 端口不可用时按 77 跳过。临时目录由测试清理，历史 tests/output 材料保留。

跟踪器只接收纯观测和时间：非法时间及拒绝后的状态保持由 `buff_track_test` 验证，图像尺寸不匹配由 `buff_detect_test` 的传统检测边界验证。回放夹具包含检测、跟踪和火控配置节点，关闭显示仍须满足模块构造契约。

报告测试结果时区分通过、失败和依赖缺失；内存串口、显示替身不能替代真实设备或 RRD 读回。Windows 本地适配检查不等于本项目支持 Windows 构建，也不等于 Linux 全量 CTest 通过。
