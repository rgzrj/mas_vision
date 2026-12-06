# 固定配置

| 文件 | 用途 |
|---|---|
| auto_aim.yaml | 装甲板检测、跟踪、火控；各模块debug只控制可视化提交 |
| auto_buff.yaml | 打符检测、跟踪、火控；当前共用的runtime和display设置 |
| hikcamera.yaml | 相机后端选择、驱动参数、内参、畸变和手眼标定 |
| serial_config.yaml | 串口设备、协议和姿态超时 |
| record.yaml | 独立采集存储、编码队列和生成回放配置的默认pipeline |
| replay.yaml | session配对回放：pipeline、输入、算法快照、输出和播放设置 |
| media.yaml | 普通图片/视频回放示例 |
| usbcamera_config.yaml | USB 后端及驱动参数示例；正式入口仍需配套标定 |

实机读取项目config中的固定文件；模块构造函数接收配置路径并在内部读取。相对资源路径相对所属YAML解析。回放使用session配置快照，避免当前标定替换录制时标定。

main只传路径，不解析配置字段；两个 pipeline 协调 ArmorDebug/BuffDebug 的帧边界，各算法按对应开关绘制。auto_buff.yaml 中的 runtime 继续保留：vision_worker 读取 max_frame_age_ms 与 max_runtime_s，帧有效期同时用于视觉处理和串口命令验收。人工测速工具位于 tools。

装甲板沿用MAS的窗口开关：armor_detector.debug、armor_track.armor_track_debug、armor_track.armor_pose_debug、armor_shoot.debug。pose窗口与原MAS一致，随track窗口启用。armor_track.plotter_enable和armor_shoot.plotter_enable单独控制UDP诊断；关闭窗口仍可采集手眼原始四角点与同帧旋转矩阵。

模式0/1为armor，2/3小符，4/5大符。首次2/4保留buff配置颜色，后续红蓝位变化才切色。RMCS的恒速/正弦运动拟合保留，不由mode强制指定。

实机输出到output/live；采集到output/record；配对和普通媒体的离线结果统一到output/replay。比赛时将各模块debug设为false；日志照常输出，之后开启显示只需修改YAML。

## 相机后端

main、record 和两个标定入口统一通过 Camera::create 读取相机 YAML。现有入口默认仍读取 hikcamera.yaml，文件名为兼容历史会话保留；camera.backend 为 hik 或 usb。旧快照缺少 backend 时按 hik 解释。

海康参数在 camera 下；选择 usb 时，同一 YAML 中须提供 usbcamera 参数段，可参考 usbcamera_config.yaml。标定与手眼参数继续位于 calibration、handeye_calibration，切换物理相机必须使用对应标定，不得沿用另一台设备的参数。

独立 camera_test 按 input.camera_config 指定相机 YAML，不再通过 input.type 选择厂商。USB 的 exposure 是驱动控制值；exposure_time_us 与 transfer_latency_ms 分别明确时间补偿的微秒和毫秒单位。
