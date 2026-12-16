# MAS 视觉工程约定

仅在确认属于本仓库时读取。以下路径用于定位与回归，修改前仍需核对当前源码；现状描述不等于已完成全量验证，也不把历史实现中的每个写法提升为通用规则。约束等级沿用 SKILL.md，当前明确任务可授权调整项目契约，但须同时评估调用方、协议、配置、回放与测试。

## 1. 目录职责与实际依赖

| 位置 | 职责与边界 |
|---|---|
| `apps/` | 实机、record、replay、两种标定入口；负责组装、运行会话与退出。录制和回放有独立 CMake 入口。 |
| `runtime/` | 实机运行调度，目标为 `vision_runtime`；依赖硬件与两套算法，硬件不反向依赖 runtime。 |
| `runtime/*_worker/` | 独立工作循环：串口收发与唯一视觉主环。 |
| `runtime/*_pipeline/` | 视觉线程内的自瞄/打符管线，不自行创建线程。 |
| `runtime/command/` | VisionCommand 的模式验收与控制包快照、绑定单帧元数据的 FrameContext。 |
| `hardware/camera/` | CameraFrame、LatestFrameSlot、Camera 接口与海康/USB 工厂。 |
| `hardware/hikcamera/`、`usbcamera/` | 设备句柄、采集、重连和设备相关缓冲；不放算法调度或应用转发队列。 |
| `hardware/serial/` | 线包协议、显式构造的串口会话、接收状态与单写多读的 PosePool。 |
| `auto_aim/` | armor_detector → armor_track/pose → armor_shoot；debug 管理领域诊断绘制。 |
| `auto_buff/` | buff_detect → buff_track → buff_shoot；传统检测与 YOLO 通过 BuffDetector 统一，debug 提供显示与数值诊断。 |
| `rm_utils/` | 数学、标定辅助、媒体 I/O、显示和 Plotter 等基础设施；不反向依赖具体自瞄/打符业务。 |
| `tests/`、`tools/` | 可断言回归与人工设备诊断/测速分开；临时 `.cache/` 和 `tests/output/` 历史材料不作生产实现入口。 |

**当前事实**：`auto_aim`、`auto_buff` 仍链接显示/调试相关目标，不是已经与 GUI 完全脱离的纯内核。不得把未来纯领域层设计当作当前保证，也不在排版、注释或局部封装任务中顺带移除已确认的 debug 能力。

**默认优先**：沿用各职责独立子目录及 `worker/pipeline` 命名。不按文件数量机械拆分；目录改名需同步 include、目标、入口和测试。`CMakeLists.txt` 的真实链接关系比理想层级图更有约束力。

### 命名和公共接口

- 新增或重构的自有代码默认采用 `snake_case` 命名文件、命名空间、函数和局部变量，私有成员附加 `_`。数学变量允许按通用 Skill 第 6 节保留 `R_`、`T_` 等大小写有含义的前缀，如 `R_camera2world`、`T_camera2world`。类、结构体、枚举、枚举成员和类型模板参数采用 `PascalCase`，具名常量采用 `kPascalCase`。保留外部协议、第三方接口和已有兼容名称，避免无关改名。
- 公共目标使用 `vision_options`、`rm_display`、`rm_io`。用 `VISION_YAML_TARGET` 适配 yaml-cpp 目标。CMake 的 `VISION_SOURCE_DIR` 指向仓库根目录。只有需要源码资源的目标才定义同名 C++ 宏，独立入口的 `PROJECT_SOURCE_DIR` 可能不同。
- 保留 `rm_utils/config/yaml_field.hpp`，调用范围限定为 `DisplayConfig`、`record::RecorderConfig`、`apps/record`、`apps/replay`，用于可选字段、可选配置段和旧格式兼容。可选字段缺席返回空值，显式 null、类型错误直接报错。显示配置归 `DisplayConfig`，存储配置归 `record::RecorderConfig`，预览、时限和回放选择由应用解释。
- `auto_aim`、`auto_buff`、`hardware` 不引入 `yaml_field.hpp`。必填参数直接用 `settings["字段"].as<T>()` 读取，并在所属模块检查单位、有限性和取值范围。确有可选参数时，显式判断字段是否缺失，再进行转换，避免错误类型被默认值掩盖。不为统一读取形式批量迁移其他模块。
- 通过 `Display::get_instance()` 取得显示入口。`start(DisplayConfig)` 立即创建会话，`start_when_ready(path, output)` 保存配置快照并等待非空布局。禁止恢复可把字符串字面量转为布尔值的启动重载。

## 2. 入口与调用链

- 实机：[apps/main.cpp](../../../../apps/main.cpp) 创建 Camera、UserSerial、VisionCommand 和两个常驻线程池任务。serial_worker 接收姿态/模式并发送控制包；串口任务独占写入 PosePool；vision_worker 只读姿态池，取帧并调度 ArmorPipeline、BuffPipeline。主线程处理 SDL 事件与退出。驱动及 SDK 可能另有线程，不能把“两个应用任务”说成“全进程仅两个线程”。
- 独立录制：[apps/record/record.cpp](../../../../apps/record/record.cpp) 创建相机、姿态消费者与录制器，接收任务只收串口，不周期发送视觉控制指令；录制保存图像、曝光/接收时间、模式和配对姿态。
- 回放：[apps/replay/armor_process.cpp](../../../../apps/replay/armor_process.cpp)、[buff_process.cpp](../../../../apps/replay/buff_process.cpp) 使用相同生产算法，保留独立编排及媒体时间。实机与回放契约一致不等于必须共用一个统一 Pipeline；新增公共流程须确有语义与维护收益。
- 两种标定入口及 camera_test、gpu_live_profile 同样经 Camera 工厂取图；更改公共接口时一并查找这些调用方。测试替身通过公共契约注入，不为测试新增生产类的可写旁路。纯跟踪合成输入使用 RuneObservation，不必创建检测器；完成帧的原图、时间、模式、颜色和 mask 断言继续在检测回归保留。

## 3. 帧、模式与指令契约

**必须保持，除非任务明确调整这些行为**：

- 使用串口已有 `VisionMode` 与 `VisionState{mode, epoch}`；避免恢复重复的 VisionTask。算法内部 RuneMode 有不同领域语义，可保留。
- 0/1 为自瞄，2/3 为小符，4/5 为大符。当前调度中 0/2/4 沿用对应 YAML 颜色，1/3/5 选择蓝色；接裁判系统时 YAML 设 red。颜色策略由调度应用，检测器负责过滤并应用颜色；跟踪层不保存或判断颜色，只消费已按当前 mode 过滤好的二维观测，换色由调度层重置跟踪模型。
- 模式版本由串口接收/重连路径产生，VisionCommand 保存同步后的验收与发送快照。视觉结果必须携带提交时的版本；不要给检测器再加可独立修改的模式来源。
- VisionCommand 的模式更新、结果验收、截止时间和发送快照共用一把锁。旧版本结果不能覆盖或撤销当前指令；当前版本失效、无姿态、无目标或无解时撤销有效标志与开火建议，保留最后目标角度，不能替换成全零包。
- 原图、曝光时间、提交模式/颜色和异步输出始终对应同一帧。切到自瞄后仍调用 BuffPipeline::poll 收取旧打符请求，再按版本丢弃，不能把占用旧图的请求长期留槽。
- 两条管线构造时注入只读 PosePool 引用，模式切换由 reset(blue) 设置后续帧颜色。自瞄 process(frame) 同步完成本帧处理，打符 submit(frame) 接收、poll() 收取并处理完成帧；不得为了签名对称给同步路径增加空轮询，也不能让换色覆盖在途帧的提交快照。
- 视觉路径先检测，再查询共享姿态池配对曝光姿态；只缺后点时条件变量等待预算为 5ms，等待期间不持有显示锁或指令锁，实际耗时受系统调度影响。等待截止、图像有效期和推理故障阈值是不同机制，不能合并一个 timeout 后宣称行为不变。
- 串口发送按 4ms 栅格调度，错过周期后跳过，空闲期兼顾接收轮询；这是调度目标，不是已保证或已测得的 250Hz。

## 4. 姿态、相机与所有权

- [UserSerial](../../../../hardware/serial/user_serial.hpp) 是入口显式构造的不可拷贝、不可移动对象；析构调用 closeSerial，设备收发任务必须先退出。接收线程直接写入 PosePool，同时维护模式版本，不再保存中转姿态队列或第二份最新姿态。
- [PosePool](../../../../hardware/serial/pose_pool.hpp) 单生产者、多读者，拒绝非有限、非递增、未来时间戳和模长过小样本；最多保留两秒/5000 点，插值不外推、不钳位。at 查询时验证新鲜度，只有缺后点时等待，clear 唤醒并终止旧会话查询。latest 返回最后保存的样本供年龄诊断，不承诺流存活；不得以返回非空替代有效性判断。
- 断连由接收路径立即清池并单次递增 epoch；5s 退避只限制重新打开设备。TX 失败只标记断连，由下次接收统一收尾。姿态池先于接收线程构造，全部读写任务退出后再销毁。
- [Camera](../../../../hardware/camera/camera.hpp) 的工厂构造合法但未打开的对象；open/close 由生命周期所有者串行调用，read 为单消费者。0ms 非阻塞，无新帧、超时或关闭时为空；取帧等待有界不代表 SDK/ioctl 的打开、回收和线程 join 一定有界。
- `camera.backend` 选择 hik/usb，历史配置缺省 backend 兼容海康；只解析启用后端配置。现有入口保留 `hikcamera.yaml` 文件名，USB 参数与对应标定须在实际使用的同一 YAML 中提供，不能只换 backend 沿用另一台相机标定。
- 海康直接复用内部采集/重连线程，队列满丢旧帧，read 取最新帧并清空其余旧帧；USB 在驱动内采集，通过 LatestFrameSlot 覆盖未读旧帧。不得无需求恢复外层转发线程/队列；应用最新值策略也不能证明设备端缓存或曝光延迟已消除。
- 图像发布后像素保持只读。海康 output_pool 检查引用占用；USB 当前固定 V4L2 且每轮使用新局部 Mat 接收 retrieve 输出。改变后端或复用方式前核实真实复制/借用契约，不能仅凭 Mat 头、move 或 refcount 推断安全，也不无证据额外 clone。
- 应用退出先通知任务、等待消费者，再关闭其使用的设备与显示。已有 g_shutdown 与 Display 单例是当前组织方式，不构成新增全局状态的理由；生命周期改造检查异常和部分启动路径，不能只替换语法为 jthread。

## 5. 算法、数学与配置

- BuffDetector 是传统检测与 YOLO 的统一入口，保持 create、submit/collect 的业务契约，绘制归 BuffDebug；调度只依赖检测、跟踪、火控和 debug 公共接口，不直接依赖网络解码、像素精修或后端槽位。
- buff_detect 处于 2D 图像空间，输出后端无关的点、轮廓、颜色、外观；网络原始下标/张量协议保留在 YOLO 适配层。PnP、大符激活灯臂板心重建、五板空间投影和 EKF 归 buff_track，避免跨层类型泄漏、重复 PnP 与重复投影。
- 沿用已确认的 RMCS 数学模型、状态定义与滤波逻辑；结构或风格整理不授权换模型。沿用模型不等于必须保留移植中产生的重复计算；复用弹道结果时须对应最终选板、时间和 max_pitch 等参数。
- [RuneCamera](../../../../auto_buff/buff_track/pose/rune_camera.cpp) 按标定读取并校验旋转/平移，PnP 与投影统一使用 OpenCV 相机轴。修改前核对实际变换式与点序，不能额外插入未经验证的换轴层。串口四元数按 wxyz 解析，空间单位与角度转换以接口、配置和公式为准。
- 相机时间采用主机 steady_clock，timestamp 为估计曝光中点，t_recv 为主机接收时刻；不是已校时的硬件曝光真值。实机火控传真实处理时刻，回放传记录/媒体时刻，暂停、单步和播放速度不能改变同一记录的预测提前量；不新增 thread_local playback_timestamp 隐式依赖。
- 检测工厂读取业务 YAML 后向基类/后端传内存节点，相机标定作为独立资源。YOLO 输入尺寸、输出布局等从模型/引擎读取并校验，不在 YAML 或多个后端分散硬编码；不将此约定扩大为全应用只能加载一次配置。
- 配置加载尚不是一个全局统一的 AppConfig：例如 ArmorShoot 使用 as<T>(默认值) 时，错误类型可能转为默认值，部分数值尚缺有限性和范围校验；配置加载成功日志不能视为参数已完整验证。这是现状，不是推荐模式；相关任务应检查失败后的一致性，不在本 Skill 更新中假称已修复或要求无关任务重写全部加载流程。

## 6. 推理、故障与显示

- Inference 拥有请求槽、CPU/GPU 资源和在途上下文；不恢复外置 YoloRequests，不由线程 dynamic_cast 选择后端。submit 满槽拒收，collect 保持 FIFO、非阻塞检查，过滤使用提交时模式与颜色；收取后仍未结算的帧上下文有自己的生命周期。
- OpenVINO/TensorRT 是编译后端选择，YAML 的 device 是该后端运行配置，不能混为同一个开关或无需求重写成插件系统。
- 当前两种后端在 failed_ 状态下保留损坏的 Runtime 至进程退出，避开无界析构等待；正常路径仍回收资源。BuffPipeline 销毁检测器而由推理层隔离 SDK 运行时。此为故障取舍，不能说成已实现设备复原、完全无泄漏或所有析构有界；改变时检查在途依赖与重复故障的增长边界，不能恢复整检测器对所有异常一概 release。
- 自瞄检测、绘制、跟踪和火控的 OpenCV/runtime_error 异常撤销该版本指令并重置自瞄状态；其他异常撤销指令后上抛；打符提交或收取失败停用检测器并清理在途帧；成功收取后的 OpenCV/runtime_error 结算异常只重置跟踪和火控，其余请求继续收取。结算阶段的 std::bad_alloc、std::logic_error 上抛，不假定所有异常均可恢复。恢复操作自身失败仍交给应用退出边界处理，不声称任意程序错误都可恢复。
- [Display::Frame](../../../../rm_utils/display/display.hpp) 同时持有帧互斥锁并负责帧结束提交；自瞄由 ArmorDebug 的绘制函数在栈内持有，打符同样由 BuffDebug 的绘制函数在栈内持有。不跨姿态等待、轮询或 pending 保存，避免同线程重入及残帧提交。
- ArmorDebug 统一持有自瞄绘制组件和帧边界，计算模块不隐式提交画面；以只读观测视图和本帧结算引用绘制，禁止跨帧保存这些借用。实机在姿态等待和算法计算后调用 draw；无姿态只绘检测并清理下游图像与曲线。BuffDebug 同样统一持有检测、跟踪和火控绘制组件；跟踪与绘制只读消费 buff_types.hpp 中的 RuneObservation，不依赖 BuffDetector，Detection 保留完成帧元信息和诊断 mask；BuffDetector 仅负责 submit/collect，不保存用于显示的上一帧结果。异步收取契约保持独立。更新调用链时覆盖实机、回放、工具和显示测试。
- SDL/Rerun 按 YAML 选择后端，未选中后端不初始化；保留 SDL 图像提交 30fps 上限与最新帧策略。图像采样不限制算法频率，数值诊断可有独立采样语义，不给检测增加无需求的 120fps 节流。
- OpenCV 线程数在进程入口统一设定，检测器构造和模式切换不互相覆盖；OpenVINO 推理线程单独配置。运行日志用统一 MasLog，日志启动先于算法、收尾晚于生产者；CLI 帮助文本按自身用途处理。

## 7. 构建与验证入口

标准 C++ 回归用 `tests/CMakeLists.txt` 的 `vision_add_test`，需要源码根目录宏时传 `WITH_SOURCE_DIR`。选 `unit` 或 `integration`，固定回归加 `regression`，按实际依赖附加 `hardware` 或 `display`。仅真实基准使用 `performance`。特殊命令可以单独注册。可通过 `ctest --preset dev -N` 查清单，再用 `-L unit` 或 `-LE "hardware|display"` 筛选。过滤测试不能移除配置及链接阶段的 SDK 依赖。

**当前事实**：`cmake/ProjectOptions.cmake` 声明 Linux、项目自有目标 C++23，GNU 编译器最低 13；顶层 CMake 最低 3.22，基础 OpenCV 最低 4.5。尊重现有标准，不因通用 Skill 默认 C++20 而降级。第三方目标沿用自己的设置。

- 常用预设来自 `CMakePresets.json`：`cmake --preset dev`、`cmake --build --preset dev`、`ctest --preset dev`；release 默认不启用 BUILD_TESTING。Python 可用时，tests/CMakeLists.txt 登记 openvino_discovery_test，以临时包夹具验证 SDK 查找规则，不加载推理运行库。生成器、SDK 路径和具体环境先查 [README.md](../../../../README.md) 与现有缓存，不无需求切换。
- 自有目标经 vision_target_options 配置；公开/私有依赖由模块 CMake 声明。OpenVINO 默认路径及 `-DYOLO_RUNTIME=TENSORRT` 选择见后端配置；独立 record/replay 不应为表面统一被迫链接所有实机依赖。
- 选择与改动相关的回归：模式/时效查 vision_routing_test、vision_runtime_test；姿态查 pose_pool_test、serial_state_test；相机契约查 latest_frame_slot_test、camera_factory_test；推理生命周期查 inference_wait_test；显示查 armor_visual_test；弹道上限查 armor_shoot_test；录制/回放查相应 tests/apps 和 tests/auto_aim。
- 模型、媒体素材、显示环境与设备 SDK 可能限制可运行测试；先说明条件。源码判断、目标图生成、替身链接、固定回放、真实 SDK 与实机测试分别报告，不能用 Windows 本地适配检查替代 Linux 全量 CTest。

## 8. 已体现原则及使用边界

| 源码事实 | 应保留的判断方法 |
|---|---|
| Camera 工厂 + open/read/close，BuffDetector 的 submit/collect | 统一业务契约允许生命周期与异步操作组合；public 数量不是评价标准。 |
| 共享 PosePool 单写多读 + VisionCommand 验收 | 姿态池管理样本与会话边界，指令箱管理模式版本和控制验收，各有唯一写入契约。 |
| 两套 pipeline 常驻，打符旧请求继续排空 | 资源完成与业务结果失效不同，版本过期不能代替设备收尾。 |
| Display::Frame 持锁且析构提交，GPU 故障 Runtime 隔离 | RAII 仍需审查作用域、析构副作用和阻塞，不仅检查是否使用智能指针。 |
| 回放显式传处理时刻，ArmorShoot 复用迭代结果 | 复用须保持时间与参数语义；结构重构不能夹带数学或调度改动。 |
| 测试包含模式切换、后点等待、重连、显示面板与仰角上限 | 用可观察的契约验证改动，不能把一次测试通过说成全部性能与实机效果已验证。 |

项目偏好：runtime 头文件以 ArmorPipeline 的布局为参考，公开操作按需写中文契约，成员和在途结构说明职责、归属、时间与有效期；显然的查询用简短注释即可。不强制每个函数都套相同模板，不借统一注释修改接口或行为。

本文件不是全仓合规证明，也不是新架构授权。保留现有数学、协议、显示能力和兼容行为；发现相关偏离时如实说明，以当前任务和证据决定是否修改。
