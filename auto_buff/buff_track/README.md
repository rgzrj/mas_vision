# 能量机关跟踪

## 模块边界

`auto_buff` 按二维检测与三维跟踪分层：

```text
图像
  -> buff_detect：输出原图像素坐标
  -> buff_track/pose：PnP、手眼标定、三维投影
  -> buff_track/track：关联、EKF、运动拟合
  -> buff_track/predict：未来状态与瞄准点
```

- `buff_detect` 只认识图像坐标，不读取相机外参，也不生成三维位置。
- `buff_track` 不读取 YOLO 的类别通道和关键点下标，只消费 `RuneObservation` 中的 `RuneIcon`、`Board`、`LightArm`，不依赖检测器对象或完成帧元信息。
- 颜色由 mode/调度层决定并在检测层过滤；跟踪层不保存或判断颜色，只消费已过滤的二维观测，换色由调度层重置跟踪模型。
- `PoseDetection` 是 YOLO 适配层的私有协议，不能进入公共类型或跟踪层。
- 未激活板和小符已激活圆环都可以提供四点；大符激活灯臂只提供灯臂观测，板心由空间几何重建。

## 坐标系定义

| 坐标系 | 原点 | X 轴 | Y 轴 | Z 轴 | 说明 |
| --- | --- | --- | --- | --- | --- |
| 图像坐标 `{I}` | 图像左上角 | 向右 | 向下 | 无 | 单位为像素 |
| 符面局部坐标 `{R}` | 机构转动中心 | 正视符面时向右 | 正视符面时向下 | 沿符面法线指向机构背面 | 单位为米，右手系 |
| 相机坐标 `{C}` | 相机光心 | 图像向右 | 图像向下 | 沿光轴向前 | OpenCV 相机坐标，单位为米 |
| 云台坐标 `{G}` | 云台转轴中心 | 向前 | 向左 | 向上 | 与电控约定一致 |
| 世界坐标 `{W}` | 当前云台中心 | 参考方向向前 | 参考方向向左 | 向上 | 方向由 IMU 给出 |

符面局部坐标和相机坐标采用相同的轴顺序，是为了让 PnP、投影和灯臂重建直接使用 OpenCV 接口。二者的原点和实际朝向不同，仍然需要旋转和平移。

### 机构转动中心是什么

机构转动中心是五块符板共同绕转的圆心，不是某一块符板的中心，也不是图像中 R 字样的表面位置。

- 符面局部坐标原点：机构转动中心。
- R 标模型点：`(0, 0, -0.1)` m，表示它相对符面向相机方向突出 0.1 m。
- 零角度符板中心：`(0, -0.7, 0)` m。
- 符板绕局部 `+Z` 轴旋转。

第 `slot` 块板在转角 `angle` 下的位置为：

```text
alpha = angle + slot * 72°
x =  0.7 * sin(alpha)
y = -0.7 * cos(alpha)
z =  0
```

对应代码是 `rune_board_point()`。几何只在这一处定义，PnP、EKF 投影和火控都复用它。

## 姿态解算

### 转换链

```text
符面局部点
  -> PnP 得到相机坐标
  -> 手眼标定得到云台坐标
  -> IMU 姿态得到世界坐标
```

本文采用列向量。`R_A2B` 表示把 A 坐标系下的向量转换到 B 坐标系。

### 1. PnP：符面局部坐标到相机坐标

输入：

- R 的二维像素位置；
- 一块完整符板的四端点；
- `camera_matrix` 与 `distort_coeffs`；
- `RunePagePoints` 中的五个三维模型点。

`cv::solvePnP` 返回 `rvec` 和 `tvec`：

```text
R_rune2camera = Rodrigues(rvec)
point_camera  = R_rune2camera * point_rune + tvec
```

因为符面局部原点就是机构转动中心，所以 `tvec` 表示机构转动中心在相机坐标中的位置。它不是相机在符面中的位置。

源码先用 `SOLVEPNP_EPNP` 求初值，再用 `SOLVEPNP_ITERATIVE` 优化。成功标志不够，还会检查：

- 五点平均与最大重投影误差；
- 符面法线方向；
- 符面俯仰；
- 其他待击板是否符合五等分布局。

### 2. 相机坐标到云台坐标

`hikcamera.yaml` 提供：

```yaml
calibration:
  camera_matrix: [...]
  distort_coeffs: [...]
handeye_calibration:
  R_camera2gimbal: [...]
  t_camera2gimbal: [...]
  R_gimbal2imubody: [...]
```

位置转换为：

```text
point_gimbal = R_camera2gimbal * point_camera + t_camera2gimbal
```

`R_camera2gimbal` 的输入就是 OpenCV 相机坐标，不需要在前后增加轴转换。`t_camera2gimbal` 是相机光心在云台坐标中的位置。

### 3. 云台坐标到世界坐标

串口提供 IMU 四元数。`RuneCamera::set_imu_orientation()` 先根据 `R_gimbal2imubody` 得到云台到世界的旋转，再组合手眼外参：

```text
R_camera2world = R_gimbal2world * R_camera2gimbal
t_camera2world = R_gimbal2world * t_camera2gimbal
```

于是：

```text
point_world = R_camera2world * point_camera + t_camera2world
point_camera = R_camera2world^T * (point_world - t_camera2world)
```

世界系和云台系是机器人系统的物理参考系，不能改成图像轴，否则串口 yaw、pitch 和弹道方向会失去原本含义。

## 跟踪模型

状态向量为：

```text
[center_x, center_y, center_z, rotation_speed, rotation_angle, face_yaw]
```

- `center_*`：机构转动中心的世界坐标，米；
- `rotation_speed`：符板绕符面法线的角速度，rad/s；
- `rotation_angle`：当前连续转角，rad；
- `face_yaw`：符面法线在世界水平面的偏航角，rad。

每帧执行：

1. 按曝光时间预测状态；
2. 用预测状态投影 R 和五个板心；
3. 用平方马氏距离建立观测代价；
4. 匈牙利算法完成一对一关联；
5. 对接受的观测顺序执行 EKF 校正；
6. 用真实板心校正样本更新恒速或正弦拟合。

所有三维点先由 `rune_face_to_world()` 和 `rune_board_point()` 生成世界位置，再通过 `T_camera2world.inverse()` 得到 OpenCV 相机坐标。只有 `camera.z > 0.1 m` 的点参与像素投影和关联。

## 大符激活灯臂

深大模型的状态 2 输出灯臂上的四个提示点和一个 R 提示点。检测层将其转换为后端无关的 `LightArm`：

```text
color + r_hint + arm_points + contour
```

跟踪层不再访问 YOLO 的 `state` 或关键点下标。重建步骤是：

1. 调用方先取得本帧 PnP 位姿，或使用已初始化模型在本帧的预测位姿；
2. 将灯臂提示点去畸变，得到相机射线 `(u, v, 1)`；
3. 射线与灯臂平面求交，得到符面局部初始角度；
4. 将 56 个灯臂模型点投影到原图；
5. 用实测轮廓距离图搜索最佳角度；
6. 用该角度投影半径 0.7 m 的板心。

灯臂模型在符面局部 `z=-0.0111 m` 平面上。这个偏移已写入模型点表，不能再次叠加。

重建输出只有板心，没有伪造四端点，因此：

- 可参与已初始化模型的中心关联；
- 不可单独完成模型初始化；
- 不可冒充完整待击板参与五点 PnP。

## 小符与大符

电控模式决定使用小符还是大符逻辑，不依赖图像尺寸猜测：

- 小符：状态 0/1 的四点和板心都可进入常规跟踪；
- 大符未激活板：仍使用完整四点进行 PnP 和 EKF；
- 大符已激活灯臂：使用轮廓重建板心，再进入中心关联。

## 时间与预测

所有跟踪、拟合和预热都使用曝光时间戳。`get_aimpoints(now)` 显式接收当前时间，不读取全局回放时钟。

- 恒速路径预热 3 s；
- 正弦路径预热 6 s；
- 遮挡时只预测，不添加伪造拟合样本；
- 时间倒退或中断超过 `lost_timeout_s` 时重建模型。

## 配置须知

1. `camera_matrix` 必须对应实际图像分辨率；图像若缩放或裁剪，内参也必须同步变换。
2. `R_camera2gimbal` 必须明确是 OpenCV 相机坐标到云台坐标的旋转。
3. `t_camera2gimbal` 单位为米。
4. 内部角度均为弧度，配置中明确写成角度的门限才在读取后转换。
5. PnP 初始化至少需要一个 R 和一块四点完整的未激活板；只有圆环或灯臂不能初始化。

## 代码入口

| 文件 | 职责 |
| --- | --- |
| `rune_config.hpp` | EKF 过程/观测噪声与 PnP 初始化固定门限 |
| `rune_geometry.hpp` | 物理尺寸常量、局部五点模型与符面到世界旋转矩阵 |
| `rune_feature.hpp` | 带槽位编号的二维图像特征点与关联结果 |
| `rune_projection.hpp/.cpp` | 世界系神符三维特征到当前相机图像的无状态几何投影 |
| `pose/rune_camera.cpp` | 读取相机标定与手眼标定，维护相机到世界变换 |
| `pose/rune_pnp.cpp` | 五点排序与 OpenCV PnP |
| `pose/rune_pose.hpp/.cpp` | 单帧初始位姿结构、候选误差和布局检查 |
| `pose/big_activated.cpp` | 大符激活灯臂轮廓重建板心 |
| `track/rune_state.hpp/.cpp` | 世界系状态快照、时间推进与世界系瞄准点 |
| `track/rune_model.hpp/.cpp` | 内部六维 EKF 模型、数据关联和板位有效期 |
| `track/buff_tracker.cpp` | 单帧观测组装与模型生命周期 |
| `predict/rune_predictor.hpp/.cpp` | 运动拟合参数、恒速/正弦拟合与未来投影 |

## 常见错误

| 现象 | 优先检查 |
| --- | --- |
| 左右或上下完全相反 | 手眼旋转方向、模型点顺序 |
| PnP 深度为负 | `R_camera2gimbal` 是否被误用于 PnP、模型法线方向 |
| 静止相机投影正确，云台转动后漂移 | IMU 四元数方向、曝光时间戳、`R_gimbal2imubody` |
| 大符板心落在灯臂上 | 灯臂平面偏移是否重复加入、局部转角正方向 |
| 只有灯臂时无法初始化 | 正常行为；需要 R 与完整未激活板建立符面位姿 |
| 同帧出现重复板心 | 检测端候选去重和跟踪端一对一关联门限 |
