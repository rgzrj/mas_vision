# 固定配置

| 文件 | 用途 |
|---|---|
| auto_aim.yaml | 装甲板检测、跟踪、火控；各模块debug只控制可视化提交 |
| executor.yaml | 实机能力、runtime与公共display后端设置 |
| auto_buff.yaml | 打符检测、跟踪、火控及各模块debug开关 |
| hikcamera.yaml | 相机后端选择、驱动参数、内参、畸变和手眼标定 |
| serial_config.yaml | 串口设备、协议和姿态超时 |
| record.yaml | 独立采集存储、编码队列和生成回放配置的默认pipeline |
| replay.yaml | session配对回放：pipeline、输入、算法快照、输出和播放设置 |
| usbcamera_config.yaml | USB 后端及驱动参数示例；正式入口仍需配套标定 |

实机读取项目config中的固定文件；模块构造函数接收配置路径并在内部读取。相对资源路径相对所属YAML解析。回放使用session配置快照，避免当前标定替换录制时标定。

实机显示从executor.yaml读取后端参数；vision_worker读取enable_buff与可选的runtime.max_runtime_s（缺省0不限时）。帧有效期由VisionCommand构造时统一设置，实机默认100ms。enable_buff=false时不读取打符私有配置、不创建打符管线；收到打符模式时撤销指令并按epoch告警一次，继续读取图像，串口继续更新共享姿态池。各模块debug控制显示提交，全关时不创建显示会话。此开关不移除程序的编译和链接依赖。

装甲板沿用MAS的窗口开关：armor_detector.debug、armor_track.armor_track_debug、armor_track.armor_pose_debug、armor_shoot.debug。pose窗口与原MAS一致，随track窗口启用。armor_track.plotter_enable和armor_shoot.plotter_enable单独控制UDP诊断；关闭窗口仍可采集手眼原始四角点与同帧旋转矩阵。

模式0/1为armor，2/3小符，4/5大符。首次2/4保留buff配置颜色，后续红蓝位变化才切色。RMCS的恒速/正弦运动拟合保留，不由mode强制指定。

实机输出到output/live；采集到output/record；配对和普通媒体的离线结果统一到output/replay。比赛时将各模块debug设为false；日志照常输出，之后开启显示只需修改YAML。

## 相机后端

main、record 和两个标定入口统一通过 Camera::create 读取相机 YAML。现有入口默认仍读取 hikcamera.yaml，文件名为兼容历史会话保留；camera.backend 为 hik 或 usb。旧快照缺少 backend 时按 hik 解释。

海康参数在 camera 下；选择 usb 时，同一 YAML 中须提供 usbcamera 参数段，可参考 usbcamera_config.yaml。标定与手眼参数继续位于 calibration、handeye_calibration，切换物理相机必须使用对应标定，不得沿用另一台设备的参数。

独立 camera_test 按 input.camera_config 指定相机 YAML，不再通过 input.type 选择厂商。USB 的 exposure 是驱动控制值；exposure_time_us 与 transfer_latency_ms 分别明确时间补偿的微秒和毫秒单位。

## 录制与回放配置

record.yaml只控制采集存储、时限和预览；显示后端来自同目录executor.yaml。recording.pipeline只决定生成回放配置的默认算法。打符启用或默认回放选择buff时要求完整打符快照；否则缺少打符配置或模型可告警并跳过整套快照，配置损坏和复制失败仍报错。

replay.yaml同时支持paired和media，pipeline为armor或buff。未指定algorithm_config时，paired从frames_csv同目录取对应算法快照，media从回放YAML同目录取算法配置。显式相对路径始终以回放YAML为基准，并校验所选算法配置节点。

显示设置按回放YAML的display、默认目录executor.yaml的display、算法旧display、默认SDL依次选择，整段选择、不逐字段合并。只在缺席时回退，非法配置报错；资源路径相对实际选中的配置文件。回放不应用executor的实机能力开关和runtime参数。普通媒体示例见replay.yaml，不再单独维护media.yaml。
