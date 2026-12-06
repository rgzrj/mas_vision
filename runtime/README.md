# 实机运行调度

runtime 只负责设备与算法的运行组织，硬件驱动不依赖本目录。主线程处理 SDL 事件，串口与视觉各有一个常驻任务。

- command/：VisionCommand 管理模式版本、指令有效期与最后角度；FrameContext 携带原图和提交时的模式，统一检查帧时效。
- serial_worker/：生产姿态样本和一致性快照，接收模式并周期发送验收后的控制包。
- vision_worker/：独占 PoseHistory，调用 Camera::read 获取最新帧，选择模式并轮询两套流水线。
- armor_pipeline/：持有自瞄 detector/track/shoot；检测后最多等待姿态后点 5ms。绘制只在 poll 结算时开启局部 Display::Frame，换模式可直接丢弃待处理帧。
- buff_pipeline/：保留 submit/collect 双槽契约；切到自瞄后继续收取旧请求，丢弃旧 epoch 结果。检测异常后停用打符，自瞄继续运行。

两个 pipeline 均不创建线程。检测、跟踪和火控数学模型保持原实现；回放保持独立编排，使用相同生产算法。

相机由 hardware::Camera::create 根据 camera.backend 创建。HikCamera 直接使用驱动已有的采集/重连线程及最新帧队列；UsbCamera 内部采集线程通过 LatestFrameSlot 发布最新帧。不再保留应用层相机转发任务、外层 SPSC 队列或全局 USB 配置管理器。

Camera::read(0ms) 不等待；正超时只约束取帧等待，不代表底层 SDK/ioctl 全部可立即中断。USB 使用 V4L2 waitAny 后 retrieve，正常轮询等待为 50ms；首次启动、控制设置与驱动故障退出时延仍需在 Linux 设备验证。

每个进程只能有一个消费者排串口 SPSC 姿态队列。重连 valid_from 同时裁剪已消费历史和拒绝尚未消费的旧样本；最新姿态快照不消费队列。

模式切换、过期、无姿态或无目标均撤销有效标志和开火建议，保留最后角度。g_shutdown 由应用入口定义；先通知停止，等待工作任务，再关闭设备及显示。

USB 帧就绪接口依据 [OpenCV 4.5 VideoCapture 文档](https://github.com/opencv/opencv/blob/4.5.0/modules/videoio/include/opencv2/videoio.hpp#L762-L779)：waitAny 已抓取就绪帧，之后使用 retrieve。
