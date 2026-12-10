# 独立采集

```bash
./build/mas_vision_record config/record.yaml
```

采集器通过相机工厂及串口接收，不运行检测、跟踪或火控。原始图像、曝光和接收时间、曝光时刻姿态及有效标志、mode保存在同一session；缺姿态不丢图、不伪造四元数。编码队列满或写入失败会报告错误。

配置快照包含executor.yaml、auto_aim.yaml、hikcamera.yaml、serial_config.yaml及对应模型；打符资源完整时一并保存auto_buff.yaml和对应模型。IR的XML/BIN一起复制。recording.pipeline只决定生成的replay.yaml默认使用哪套算法，不影响采集内容。

程序无参数时从项目config读取record.yaml。相机和串口仍各自通过带路径的构造函数读取自己的固定配置。

快照实现在本目录的session.cpp/.hpp。采集器可单独配置构建，不检查OpenVINO、不编译armor/buff算法或实机业务线程：

```bash
cmake -S apps/record -B build-record
cmake --build build-record -j8
./build-record/mas_vision_record config/record.yaml
```

仍需海康MVS、基础图像依赖及显示依赖。

预览开关留在record.yaml，后端设置读取同目录executor.yaml。enable_buff=true或recording.pipeline=buff时，打符快照必须完整；否则缺少打符配置或模型只告警并跳过整套打符快照，配置损坏、权限和复制错误仍终止录制。新生成的replay.yaml不固定algorithm_config，可通过pipeline选择已保存的任一算法。
