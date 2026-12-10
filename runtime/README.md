# 实机运行调度

runtime 只负责设备与算法的运行组织，硬件驱动不依赖本目录。主线程处理 SDL 事件，串口与视觉各有一个常驻任务。

- command/：VisionCommand 管理模式版本、指令有效期与最后角度；FrameContext 携带原图和提交时的模式，统一检查帧时效。
- serial_worker/：直接写入共享 PosePool，发布模式版本并周期发送验收后的控制包。
- vision_worker/：只读 PosePool，调用 Camera::read 获取最新帧，选择模式并调度两套管线。
- armor_pipeline/：持有自瞄 detector/track/shoot；process 同步完成检测、姿态配对和结算。等待后点的预算为 5ms；等待前后均验收版本与时效，绘制才开启局部 Display::Frame。
- buff_pipeline/：保留 submit/collect 双槽契约；切到自瞄后继续收取旧请求，丢弃旧 epoch 结果。提交或收取失败后停用打符；成功收取后的 OpenCV/runtime_error 帧异常只重置跟踪与火控，保留其他在途请求。

两个 pipeline 均不创建线程。检测、跟踪和火控数学模型保持原实现；回放保持独立编排，使用相同生产算法。

两条管线构造时注入指令箱与只读姿态池引用，二者须存活至管线销毁；模式切换统一调用 reset(blue) 设置后续帧颜色。自瞄 process(frame) 同步完成检测与本帧处理；打符 submit(frame) 返回接收状态，poll() 收取检测结果并完成本帧处理。打符在途请求保留提交时颜色，后续 reset 不改写旧请求；enable_buff 仅控制配置加载和构造，构造后的主环按 buff_pipeline 是否存在分派。

相机由 hardware::Camera::create 根据 camera.backend 创建。HikCamera 直接使用驱动已有的采集/重连线程及最新帧队列；UsbCamera 内部采集线程通过 LatestFrameSlot 发布最新帧。不再保留应用层相机转发任务、外层 SPSC 队列或全局 USB 配置管理器。

Camera::read(0ms) 不等待；正超时只约束取帧等待，不代表底层 SDK/ioctl 全部可立即中断。USB 使用 V4L2 waitAny 后 retrieve，正常轮询等待为 50ms；首次启动、控制设置与驱动故障退出时延仍需在 Linux 设备验证。

PosePool 由串口接收任务单写，视觉、录制和标定只读；最多保存两秒、5000 个样本，不再维护中转姿态队列。内部短锁保护查询，等待后点时条件变量释放锁。断连立即清池、升会话版本并唤醒旧查询，5s 退避只限制重连尝试。池必须先于接收任务构造，并在全部读写任务退出后销毁。

打符仍按提交顺序收取，一次 poll 最多结算一帧；旧版本结果不等待姿态。两条管线等待时不持有显示锁或指令锁。5ms 是等待预算，实际耗时受系统调度和锁竞争影响。VisionCommand 构造时统一设置帧有效期，默认 100ms，截止点失效；executor.yaml 只保留可选运行时限，不再保存帧有效期。

模式切换、过期、无姿态或无目标均撤销有效标志和开火建议，保留最后角度。g_shutdown 由应用入口定义；先通知停止，等待工作任务，再关闭设备及显示。

USB 帧就绪接口依据 [OpenCV 4.5 VideoCapture 文档](https://github.com/opencv/opencv/blob/4.5.0/modules/videoio/include/opencv2/videoio.hpp#L762-L779)：waitAny 已抓取就绪帧，之后使用 retrieve。

管线异常边界覆盖检测、绘制、跟踪和火控。自瞄检测或结算的 OpenCV/runtime_error 异常撤销对应版本指令，重置跟踪与火控并沿用当前颜色；其他异常撤销指令后上抛；打符提交或收取失败撤销在途指令并停用检测器；成功收取后的 OpenCV/runtime_error 帧异常只撤销当前版本指令、重置跟踪与火控，保留检测器及其他在途帧。结算阶段的 std::bad_alloc、std::logic_error 及恢复失败交给应用退出边界。显示帧在栈展开时取消。UserSerial 由入口显式构造，收发任务退出后析构关闭设备；传输替身仍用于串口与视觉集成回归。
