# 打符调试

`BuffDebug` 管理打符调试窗口布局和实机单帧提交。`BuffDebugBase` 为三个绘制子类提供开关、窗口名、FPS 统计和图元提交。计算模块不隐式绘制；实机与回放在结算后调用 `BuffDebug::draw(timestamp, image, observation, Tracking{tracking, aimed})`。

| 文件 | 持有位置 | 职责 |
|---|---|---|
| buff_debug.hpp/.cpp | Pipeline / 回放 | 开关、窗口名、FPS、图元提交、布局与无效状态文字 |
| visualize/detect_debug.hpp/.cpp | BuffDebug::Impl | 过滤后的板/R/灯臂、原始网络分数及计数 |
| visualize/track_debug.hpp/.cpp | BuffDebug::Impl | 运动拟合、六维 EKF 与协方差、关联观测和未来投影 |
| visualize/shoot_debug.hpp/.cpp | BuffDebug::Impl | 本帧云台角、目标角、差值、飞行时间与发射建议 |
| blueprints | 布局维护工具 | 三个开关对应的七种 Rerun 布局 |

开关分别为 `auto_buff.detect.common.debug`、`auto_buff.track.debug`、`auto_buff.shoot.debug`。BuffDebug 在构造时读取绘制开关；算法分别读取计算参数，显示后端继续由公共 `Display` 根据 `display.backend` 选择 SDL 或 Rerun。SDL 为 detect、track、shoot 三个独立窗口，事件由主线程 `Display::poll()` 处理。

检测公共入口负责后端计算与模式/颜色过滤；绘制只读使用 RuneObservation，不依赖检测器或保存跨帧结果；Detection 继续负责完成帧的原图、时间、模式、颜色和 mask。跟踪与火控完成计算后统一绘制。SDL在采样后持有只读图像引用，主线程负责纹理上传与绘制；图元只在本帧需要显示图像时构建。FPS在图像采样之前累计模块处理调用，不代表窗口刷新率或纯网络推理速度。

`BuffDebug::draw()` 内部通过 `Display::begin_frame()` 的 RAII 事务提交整帧显示；显示锁不跨检测收取、姿态等待或算法计算。仅检测的预览工具可直接持有 DetectDebug 并自行管理局部帧。SDL不创建RRD或整理Rerun数值；Rerun图像采样与逐帧数值记录分开。缺姿态或模式停用时，`draw()` 缺省 Tracking 或 `mode_unavailable()` 更新状态文字，并按已开启的窗口调用子类 `clear()` 清理曲线和空间点；无效数值写 NaN，防止继续显示旧模型。检测原始候选序号只代表当前帧顺序，不是跨帧 ID。

报告、标注视频和性能 CSV 不属于实时调试层。视频及姿态只由 `apps/record` 采集；`apps/replay` 只读取、运行生产算法和显示，输出简要运行统计。测速位于 `tools/buff_profile.cpp` 与 `tools/yolo_profile.cpp`。
