# WUTA-FSD 系统模块详解与模块间通信

> 代码基线：`GaoMingHa0/WUTA-FSD`，分支 `mpc_test`（与 `origin/mpc_test` 同步）。以当前工作区源码为准。
>
> 说明：本文保留 FSD 独立感知、建图和硬件链路；运行保护按闭环方案约定描述，不代表实车已验证。WUTA 顶层仿真仅用赛道 YAML 真值锥桶地图（蓝左黄右、红起终区、橙起终线），不启动检测、上色、融合或建图，不读取参考轨迹。中心线仍由规划生成，定位仍走模拟 INS、EKF 和定位管理，点云供自检、KISS 和显示。
>
> 仓库内共有 15 个自建 ROS2 包；`kiss-icp`、`robot_localization` 为已初始化的 git 子模块（`robot_localization` 钉在 3.5.4，`8696ee5`），`zed_wrapper`、`rslidar_sdk` 由外部提供。对这两个外部件的描述依据是**接口行为与 yaml 实参**，不是其源码正文。

***

## 一、系统总览

### 1.1 分层与职责

| 层 | 包 | 一句话职责 |
| --- | --- | --- |
| 感知 | `lidar_detection` | 激光点云 → 锥桶 3D 坐标（无色） |
| 感知 | `camera_detection` | 图像 → 锥桶 2D 框 + 颜色概率 → 双目深度反投影 3D |
| 感知 | `detection_fusion` | 雷达几何 + 相机颜色/语义，前融合成一份锥桶列表 |
| 定位 | `kiss_icp_wrapper` | LiDAR 里程计 + 增量安全门（sanitizer） |
| 定位 | `localization_manager` | 双定位源切换（EKF / NDT）、对外发布唯一位姿与可用性 |
| 定位 | `ndt_localization` | 建图完成后用先验点云地图做匹配定位（当前配置未启用） |
| 建图 | `cone_map_builder` | 多帧锥桶 → 全局锥桶地图（含颜色投票与闭环判定） |
| 规划 | `boundary_detector` | 锥桶地图 → 赛道中心线 + 路径置信度 |
| 规划 | `path_generator` | 中心线 + 赛项配置 → 带目标速度的最终航点 |
| 控制 | `controller` | 航点 → LTV-MPC 转角/加速度请求 + PID 纵向 → `Command` |
| 系统 | `mission_manager` | 全局状态机、消费圈次和地图质量结论、自检与急停 |
| 系统 | `can_interface` | ROS ↔ CAN 双向桥（VCU 模式、RES 发车/急停、控制帧） |
| 公共 | `wuta_msgs` / `autoware_msgs` | 自定义消息（`MissionState`、`ConeMap`、`Command`、`Lane`…） |
| 公共 | `wuta_tools` | 仅 `CMakeLists.txt` + `package.xml`，空壳占位，无节点 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A10%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E8%88%AA%E7%82%B9%20%E2%86%92%20Pure%20Pursuit%20%E8%BD%AC%E8%A7%92%20%2B%20PID%20%E7%BA%B5%E5%90%91%20%E2%86%92%20%22%7D%2C%7B%22insert%22%3A%22Command%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A13%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22wuta_msgs%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2F%20%22%7D%2C%7B%22insert%22%3A%22autoware_msgs%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A14%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E4%BB%85%20%22%7D%2C%7B%22insert%22%3A%22CMakeLists.txt%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%22%7D%2C%7B%22insert%22%3A%22package.xml%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%E7%A9%BA%E5%A3%B3%E5%8D%A0%E4%BD%8D%EF%BC%8C%E6%97%A0%E8%8A%82%E7%82%B9%5Cn%22%7D%5D%7D%5D%7D-->

### 1.2 数据主干

```
 [传感器 / 外部驱动]
   /rslidar_points ──► lidar_detection ──/perception/lidar/cones_raw──┐
   /zed/...image ────► camera_detection ──/camera/yolo/cones──► stereo_adapter
                                                                    │
                                      /perception/camera/cones ◄────┘
                                                                    ▼
                                                          detection_fusion
                                                                    │ /perception/fused/cones
                                                                    ▼
                                                            cone_map_builder
                                                                    │ /mapping/cone_map (5 Hz)
                                                                    ▼
                                                            boundary_detector
                                                                    │ /planning/centerline
                                                                    ▼
                                                             path_generator
                                                                    │ /planning/final_waypoints
                                                                    ▼
                         /localization/pose ───────────────►   controller
                                                                    │ /control/command (50 Hz)
                                                                    ▼
                                                             can_interface ──0x210──► VCU
```

定位支路与它平行、独立于感知：

```
 /rslidar_points ──► kiss_icp ──/kiss/odometry──► sanitizer ──/kiss/odometry_sanitized──┐
 /chcnav/odometry ─────────────────────────────────────────────────────────────────────┤
                                                                                       ▼
                                                                              robot_localization (EKF)
                                                                                       │ /odometry/filtered
                                                                                       ▼
                                                                              localization_manager
                                                                                       │ /localization/pose
                                                                                       │ /system/localization_ready
                                                                                       │ /system/localization_confidence
```

### 1.3 全局状态广播

`mission_manager` 是唯一的 `MissionState` 生产者，以 **10 Hz** 广播 `/system/mission_state`，几乎每个节点都订阅它来决定"我现在该不该干活、用哪套参数"。这是整个系统最重要的隐式耦合点：**改 `mission_state` 的语义等于同时改所有模块的行为**。

```
IDLE(0) ──► READY(1) ──GO──► EXPLORE(3) ──地图闭环──► MAPPING_DONE(4) ──► RACE(5) ──► FINISH(6)
   │                            │
   └──GO(inspection)──► INSPECTION(2)
   └──────────────── 任意状态 ──/system/emergency──► EMERGENCY(7)
```

***

## 二、模块逐个详解

### 2.1 `lidar_detection`（C++，单节点）

**职责**：把一帧 128 线点云压成若干"锥桶"点，只输出几何位置，不判颜色。

**输入 / 输出**

| 方向 | 话题 | 类型 | 坐标系 |
| --- | --- | --- | --- |
| 订阅 | `/rslidar_points` | `PointCloud2` | `rslidar` |
| 发布 | `/perception/lidar/cones_raw`（yaml 实值） | `ConeArray` | 点云原 frame |
| 发布 | `/perception/lidar/cones_viz` | `MarkerArray` | — |

**处理链**（`traditional_detector.cpp`）

1. 距离裁剪：`max_detection_range = 20 m`（超界点直接丢，仅用 xy 判距）。
2. 体素降采样：`voxel_leaf_size = 0.08 m`（`voxel_before_ground = true`，先降采样再滤地）。
3. RANSAC 地面分割：`ransac_distance_threshold = 0.08`、`ransac_max_iterations = 500`，且**强制约束平面法向与雷达 Z 轴夹角 ≤ `ground_max_tilt_deg = 5°`**——这是为了室内 M1 场景下不把墙、门、车板当成地面（代码注释明确写了这一点）。RANSAC 失败时退回高度阈值 `ground_z_threshold = -0.95`。
4. 欧氏聚类：`cluster_tolerance = 0.4 m`，簇点数 `3 ~ 200`。
5. 形状筛 `isConeShape`：宽度 ≤ 0.5 m、高度 0.1 ~ 0.6 m。
6. 取簇质心作为锥桶位置，`color = UNKNOWN`、`confidence = 1.0`（颜色留给下游融合）。

**失效行为**：任一阶段输出为空即返回空 `ConeArray`（不是不发），下游会当作"本帧没看到锥桶"。

**注意**：`detector_type` 还可选 `dl`，但当前实参是 `traditional`。

***

### 2.2 `camera_detection`（Python + C++ 双后端）

**职责**：图像检测 + 单目/双目 3D 化，给融合层提供"颜色"和"语义"。

**三个可执行文件**

| 可执行 | 语言 | 作用 |
| --- | --- | --- |
| `yolov8_node` | Python | Ultralytics YOLOv8（TensorRT engine），图像 → 2D 框 + 5 类颜色概率 |
| `lwdetr_tensorrt_node` | C++ | LW-DETR TensorRT 推理，同上（性能更好） |
| `stereo_detection_adapter_cpp` | C++ | 2D 框 + 配准深度图 → 3D 位置 |

**输入 / 输出**

| 方向 | 话题 | 类型 | 备注 |
| --- | --- | --- | --- |
| 订阅 | `/zed/zed_node/rgb/image_rect_color` | `Image` | **必须是用校正后的左目图** |
| 发布 | `/camera/yolo/cones`（yaml） | `CameraConeDetectionArray` | 像素坐标 `bbox_xyxy` + `color_probabilities[5]`，`position_valid=false` |
| 发布 | `/camera/yolo/image_annotated` | `Image` | 调试图 |
| 订阅（adapter） | `/camera/yolo/cones` | `CameraConeDetectionArray` | 2D 框 |
| 订阅（adapter） | `/zed/zed_node/depth/depth_registered` | `Image` | 已配准到左目的深度 |
| 订阅（adapter） | `/zed/zed_node/rgb/camera_info` | `CameraInfo` | 内参 |
| 发布（adapter） | `/perception/camera/cones` | `CameraConeDetectionArray` | 带 `position` + `covariance`，外参由相机系转到车体系 |
| 发布（adapter） | `/perception/camera/camera_info` | `CameraInfo` | 透传给融合层做投影 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A2%2C%22col%22%3A3%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%83%8F%E7%B4%A0%E5%9D%90%E6%A0%87%20%22%7D%2C%7B%22insert%22%3A%22bbox_xyxy%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%22%7D%2C%7B%22insert%22%3A%22color_probabilities%5B5%5D%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22position_valid%3Dfalse%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A3%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%B8%A6%20%22%7D%2C%7B%22insert%22%3A%22position%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%22%7D%2C%7B%22insert%22%3A%22covariance%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%E5%A4%96%E5%8F%82%E7%94%B1%E7%9B%B8%E6%9C%BA%E7%B3%BB%E8%BD%AC%E5%88%B0%E8%BD%A6%E4%BD%93%E7%B3%BB%5Cn%22%7D%5D%7D%5D%7D-->

**颜色顺序**（消息定义固定，不能改）：`0=RED, 1=YELLOW, 2=BLUE, 3=ORANGE, 4=UNKNOWN`。这与 `Cone.msg` 的常量顺序（RED=0, YELLOW=1, BLUE=2, ORANGE=3, UNKNOWN=4）一致，融合时可直接映射。

**推理参数**：`confidence_threshold = 0.25`、`nms_iou_threshold = 0.45`、输入 1280×768、`device = cuda`。

***

### 2.3 `detection_fusion`（C++，1046 行）

**职责**：把"雷达的准位置"和"相机的准颜色"合成一份锥桶列表。属于**后融合（late fusion）**，不是 BEV 前融合。

**输入 / 输出**

| 方向 | 话题 | 类型 |
| --- | --- | --- |
| 订阅 | `/perception/lidar/cones_raw` | `ConeArray` |
| 订阅 | `/perception/camera/cones` | `CameraConeDetectionArray` |
| 订阅 | `/perception/camera/camera_info` | `CameraInfo` |
| 订阅 | `/rslidar_points` | `PointCloud2`（仅 `guided_clustering` 用） |
| 发布 | `/perception/fused/cones` | `ConeArray`，**`header` 直接沿用雷达帧**（即 `rslidar`），不是 `odom` |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A4%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22PointCloud2%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%88%E4%BB%85%20%22%7D%2C%7B%22insert%22%3A%22guided_clustering%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%94%A8%EF%BC%89%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A5%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22ConeArray%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22header%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%2C%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%9B%B4%E6%8E%A5%E6%B2%BF%E7%94%A8%E9%9B%B7%E8%BE%BE%E5%B8%A7%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%88%E5%8D%B3%20%22%7D%2C%7B%22insert%22%3A%22rslidar%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%89%EF%BC%8C%E4%B8%8D%E6%98%AF%20%22%7D%2C%7B%22insert%22%3A%22odom%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

**核心流程**

1. **时间对齐**：`sync_slop_sec = 0.03`、`max_wait_sec = 0.1`、`max_queue = 20`。以雷达帧为主时间轴，取最近相机帧，超出 100 ms 直接放弃配对（宁可丢，不配错）。
2. **投影配对**：把雷达锥桶用 `odom←camera` 外参 + 内参投到像素，要求落在框内（`pixel_margin = 8 px`）；再算 3D 残差，`max_match_distance = 0.8 m` 硬门限；再过马氏门限 `mahalanobis_gate = 11.345`（3 自由度 99.5% 分位）。
3. **代价矩阵 + 最优分配**：代价 = 归一化马氏距离 + 0.25 × 像素距离，做全局最优匹配，而不是逐点贪心。
4. **歧义剔除**：同一行/列的次优与最优差值小于 `ambiguity_margin = 0.15` 时，该配对作废——防止两锥桶贴得极近时交叉配错。
5. **颜色投票**：配对成功后，若相机最高类概率 ≥ `min_color_probability = 0.6`，采用相机颜色；否则保留 `UNKNOWN`。
6. **位置策略**：`fuse_positions = false` → **位置完全信雷达**，只用相机给颜色。这是刻意的取舍：雷达 3D 精度高，双目深度在 20 m 外误差大。
7. **引导聚类（`guided_clustering = true`）**：在相机框内反投影出视锥，对落入视锥的点做**更细的二次聚类**（`guided_voxel_size = 0.05`、`tolerance = 0.15`、`depth_tolerance = 0.4`、簇 5~200 点、宽 ≤ 0.5、高 0.08~0.7），用二次质心替换原雷达质心，提升近距离位置精度。
8. `publish_unmatched_lidar = false` → **相机没看到的雷达锥桶不发布**。这是一道保守门：宁可少锥桶，也不给建图喂"没颜色/来源不明"的点。

***

### 2.4 `kiss_icp_wrapper`（LiDAR 里程计 + 安全门）

**职责**：给 EKF 提供高频平面速度与偏航角速度，同时防止 KISS 在无纹理/打滑时输出跳变污染融合。

| 节点 | 输入 | 输出 |
| --- | --- | --- |
| `kiss_icp_node`（外部） | `/rslidar_points` | `/kiss/odometry`，`publish_odom_tf = false` |
| `kiss_odom_sanitizer_node`（223 行） | `/kiss/odometry` + `/chcnav/odometry` | `/kiss/odometry_sanitized` |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A2%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fkiss%2Fodometry%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%22%7D%2C%7B%22insert%22%3A%22%2Fchcnav%2Fodometry%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

**sanitizer 的放行规则**（任一不满足即丢弃该帧，不转发）

- 数值有限、`dt ≤ 1 s`；
- 单步位移 ≤ `linear_step_margin = 0.75 m`、偏航增量 ≤ `yaw_step_margin = 0.35 rad`；
- 与 INS 的速度分歧 ≤ `max_ins_speed_disagreement = 5.0 m/s`、偏航角速度分歧 ≤ `1.0 rad/s`；
- 绝对速度 ≤ 20 m/s、偏航角速度 ≤ 3 rad/s；
- 保留 `ins_timeout = 0.25 s` 的 INS 对齐窗及增量限制，超窗仅做几何自检；旧帧不得覆盖基线。

输出是**车体系速度**（`vx, vy, vyaw`），不含位姿——KISS 的全局位姿**永远不参与**融合，避免与 INS 的绝对位姿打架。

***

### 2.5 `robot_localization`（EKF，50 Hz）

**职责**：系统里唯一的 `odom → base_link` TF 发布者，也是"位姿"的唯一来源。

| 输入 | 内容 | 被采纳的分量 |
| --- | --- | --- |
| `odom0 = /kiss/odometry_sanitized` | 车体系速度 | `vx, vy, vyaw`（仅速度） |
| `odom1 = /chcnav/odometry` | CG-410 组合导航 | 位置 xyz、姿态 rpy、`vx`、`vyaw`（绝对参考） |

关键配置：

- `frequency = 50.0`、`two_d_mode = false`（赛道不绝对水平，保留 3D）；
- `world_frame = odom`、`publish_tf = true` → 只发 `odom→base_link`；
- `odom0_twist_rejection_threshold = 3.0`、`odom1_pose_rejection_threshold = 5.0`（后者放宽以免正常 GNSS 噪声被拒）。

**注意**：`fuse_kiss_odometry` 关闭时（仿真默认），sanitizer 不启动，EKF 只融合 INS，此时上游 `odom0` 为空——EKF 仍能工作，因为位置姿态全由 `odom1` 提供。

***

### 2.6 `localization_manager`（151 行）

**职责**：选择 EKF/NDT 定位源，独占位姿、就绪、置信度、`/system/localization_mode` 和正式 `/system/lap_count` 发布。

| 方向 | 话题 | 说明 |
| --- | --- | --- |
| 订阅 | `/system/mission_state` | 按任务阶段选择定位源，状态消息中的 `localization_mode` 为兼容字段 |
| 订阅 | `/odometry/filtered` | EKF 位姿（KISS 模式） |
| 订阅 | `/ndt/pose` | NDT 位姿（NDT 模式） |
| 发布 | `/localization/pose` | `PoseStamped`，**`frame_id` 强制写成 `"map"`** |
| 发布 | `/system/localization_ready` | `Bool` |
| 发布 | `/system/localization_confidence` | `Float32`，0~1 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E8%AF%BB%20%22%7D%2C%7B%22insert%22%3A%22localization_mode%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%88%22%7D%2C%7B%22insert%22%3A%22LOC_KISS_ICP%3D0%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2F%20%22%7D%2C%7B%22insert%22%3A%22LOC_NDT%3D1%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%89%E4%B8%8E%20%22%7D%2C%7B%22insert%22%3A%22state%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A4%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22PoseStamped%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22frame_id%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%2C%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%BC%BA%E5%88%B6%E5%86%99%E6%88%90%20%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5C%22map%5C%22%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%2C%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

**三个不显眼但重要的行为**

1. **置信度公式**：`exp(-0.5·(σx²+σy²) - 2·σyaw²)`，直接由 EKF 协方差算出，NDT 模式恒为 1.0（`PoseStamped` 不带协方差）。
2. 进入 `EMERGENCY` / `FINISH` 置不可用；正常完赛后停发定位不触发驾驶超时。
3. 校验 EKF/NDT 采样戳、有限性、姿态和 frame；EKF 模式同时监视 `/chcnav/odometry`，不能只靠预测续期。无效即撤销 ready，不能用缓存恢复。仅合格位姿参与正式计圈，按采样时间计时，失效间隔不补算过线。

***

### 2.7 `ndt_localization` + `map_saver`（当前未启用）

| 节点 | 输入 | 输出 |
| --- | --- | --- |
| `ndt_localization` | `/rslidar_points`、`/initialpose`、`/system/mission_state` | `/ndt/pose`、`/ndt/path`、`/ndt/aligned_cloud` |
| `map_saver` | 点云 + `/odometry/filtered` + mission | `/ndt/map_ready`、`/tmp/wuta_lidar_map.pcd` |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A2%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E7%82%B9%E4%BA%91%20%2B%20%22%7D%2C%7B%22insert%22%3A%22%2Fodometry%2Ffiltered%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20mission%5Cn%22%7D%5D%7D%5D%7D-->

参数：`ndt_resolution = 1.0 m`、`max_iterations = 30`、`transform_epsilon = 0.01`、`scan_voxel_size = 0.5`，`map_saver` 以 0.2 m 体素、0.5 m 累积间距落盘。

**重要事实**：`localization_manager.yaml` 里 `prefer_ndt_in_race = false`，所以**比赛圈仍用 KISS/EKF 定位，NDT 链路实际上没有进入运行路径**。代码保留但不生效——排查定位问题时不要往 NDT 上找。

***

### 2.8 `cone_map_builder`（778 行）

**职责**：把逐帧锥桶观测累积成一张带颜色的全局地图，并判断"这一圈跑完了没有"。

| 方向 | 话题 | 说明 |
| --- | --- | --- |
| 订阅 | `/perception/lidar/cones` | 实车经 launch remap 到 `/perception/fused/cones` |
| 订阅 | `/localization/pose` | 用于跳变保护与闭环判断 |
| 订阅 | `/system/lap_count`（latched） | 圈数达标即闭环 |
| 发布 | `/mapping/cone_map` | `ConeMap`，**5 Hz（200 ms）** |
| 发布 | `/mapping/cone_map_viz` | `MarkerArray` |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%AE%9E%E8%BD%A6%E7%BB%8F%20launch%20remap%20%E5%88%B0%20%22%7D%2C%7B%22insert%22%3A%22%2Fperception%2Ffused%2Fcones%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

**处理链**

1. **按采集时刻查 TF**：`lookupTransform("map", sensor_frame, cones.header.stamp)`，超时 `tf_lookup_timeout_sec = 0.1`；失败进 pending 队列（上限 20、保留 0.5 s），由 20 ms 的 `tf_retry_timer` 重试；`use_latest_tf_fallback = false` → **宁可丢帧也不用错误时刻的变换**（高速下用最新 TF 会把锥桶"甩"出几米）。
2. **逐帧关联**：与已有轨迹做最近邻匹配，`merge_distance = 0.5 m`；同帧共视保护——同一个物理锥桶在同一帧里只能喂给一条轨迹。
3. **在线收敛合并**：`consolidation_distance = 1.0 m`，但**只合并"从未同帧共视过"的两条轨迹**（否则会把左右两个锥桶并成一个）。
4. **颜色融合**：已知色按多帧投票；`UNKNOWN` 用"最近一次车体左右观测"补——`y > 0` 判 `BLUE`、`y < 0` 判 `YELLOW`（`assign_colors = true`，实车 launch 会改成 `False` 交给融合层定色）。
5. **发布过滤**：`hit_count ≥ min_hit_count = 3` 才进地图，`confidence = min(1, hit/5)`。
6. **闭环判定**（两条通路，满足其一）
    - 圈数通路：`/system/lap_count ≥ mapping_laps(1)`；
    - 几何回退：累计里程 > `start_skip_distance = 30 m`，且回到起点 < `loop_closure_distance = 3 m`，且朝向差 ≤ 60°，且锥桶数 ≥ `min_cones_for_closure = 10`。
7. 闭环后**再合并一次**、置 `is_closed = true`、冻结地图（之后位姿跳变不再触发告警，因为地图已不可变）、落盘 `/tmp/wuta_cone_map.yaml`。

**并发设计**：`MultiThreadedExecutor` + 两个 `MutuallyExclusive` 回调组——`pose_cbg` 独立（位姿不能被点云处理阻塞），`cones_cbg` 串行（点云、闭环、发布共用一把锁，避免 deque 竞态）。

**跳变保护**：位姿单步 > `localization_jump_threshold(1.0 m) + max_speed(15 m/s)·dt` 时暂停建图 `cooldown(2 s)`。

***

### 2.9 `boundary_detector`

**职责**：从锥桶地图提取赛道中心线，并给出这条中心线"可信到什么程度"。

| 方向 | 话题 | 类型 |
| --- | --- | --- |
| 订阅 | `/mapping/cone_map` | `ConeMap` |
| 订阅 | `/localization/pose` | `PoseStamped` |
| 订阅 | `/system/mission_state` | `MissionState` |
| 发布 | `/planning/centerline` | `Lane`，`frame_id = map` |
| 发布 | `/planning/centerline_viz` | `MarkerArray` |
| 发布 | `/planning/global_centerline_ready` | `Bool`，**latched** |
| 发布 | `/planning/path_confidence` | `Float32`，**latched** |

**三套几何策略（按"信息完整度"降级）**

1. **局部配对（online）**：在 `pairing_distance = 15 m` 内取蓝/黄锥桶做左右配对，取中点连成中心线。15 m 这个值要覆盖 MPC 8 m 匹配窗与本车当前速度下约 0.5 s 的路径，且不能跨过发卡弯对侧锥桶。全局中心线冻结时不再单独平滑，统一由 `path_generator` 重采样后做一次。
2. **全局配对（frozen）**：地图闭环后按环路拓扑配对，宽度门限 `1.5 ~ 7.5 m`，去重 `0.75 m`；若颜色标签有误导致闭合失败，退回**几何配对**——用每个锥桶的局部切线方向筛"横向配对"（`global_geometry_neighbor_count = 8`、`neighbor_distance = 5.0`、`max_tangent_alignment = 0.45`）。
3. **直线加速专用拟合**：`acceleration` 段，蓝左黄右各拟合一条直线（`inlier_distance = 0.25`、`min_inlier_ratio = 0.65`、`min_span = 4.0`、宽 `1.5~7.5`、与车头夹角 ≤ 0.60 rad、两线平行度 ≤ 0.14 rad），稳定 `3` 帧才输出。这条拟合结果**同时被 `path_generator` 借去当"直线方向锚"**。

**置信度公式**（写死在代码里）：

```
confidence = 0.45·coverage + 0.25·closure_score + 0.30·avg_cone_confidence
coverage ∈ [0,1]（航点覆盖锥桶比例）
closure_score = 1 - 最佳闭合距离 / global_max_closure_distance(8 m)
```

发布阈值：`global_min_coverage_ratio = 0.60`、`global_min_waypoints = 20`、`delaunay_min_waypoints = 3`。

***

### 2.10 `path_generator`

**职责**：把"中心线/固定几何"变成"每点带目标速度的航点"，并做赛项分发与速度规划。轨迹记录已迁至 `system/wuta_logger`，本节点不再订阅 `/chcnav/velocity`、`/control/command` 或写 CSV。

| 方向 | 话题 | 说明 |
| --- | --- | --- |
| 订阅 | `/system/mission_state` | 赛项分发（10 Hz 驱动非循迹赛项重发） |
| 订阅 | `/planning/centerline` | 循迹中心线（`onCenterline` 直接转发） |
| 订阅 | `/localization/pose` | 局部地平线进度推进与切片起点 |
| 订阅 | `/planning/global_centerline_ready` | latched |
| 订阅 | `/planning/path_confidence` | latched，映射速度帽 |
| 订阅 | `/system/localization_ready` + `/system/localization_confidence` | 门控与降速 |
| 订阅 | `/system/lap_count` | 第 2/3 圈限速切换、正式圈数达标后切换停车路径 |
| 发布 | `/planning/final_waypoints` | `Lane`，`linear.x` 为目标速度、`angular.z` 为有符号曲率 κ |
| 发布 | `/planning/driven_trajectory_viz` | `MarkerArray`（最终路径统一由控制侧 `/control/target_viz` 绘制） |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A2%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%BE%AA%E8%BF%B9%E4%B8%AD%E5%BF%83%E7%BA%BF%EF%BC%88%22%7D%2C%7B%22insert%22%3A%22onCenterline%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%9B%B4%E6%8E%A5%E8%BD%AC%E5%8F%91%EF%BC%89%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A6%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fsystem%2Flocalization_ready%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%22%7D%2C%7B%22insert%22%3A%22%2Fsystem%2Flocalization_confidence%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A8%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%86%99%20%22%7D%2C%7B%22insert%22%3A%22driven.csv%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

**赛项分支（`onMissionState` 内）**

| 赛项 | 路径来源 | 发布节奏 | 速度 |
| --- | --- | --- | --- |
| `TRACKDRIVE` | 全局冻结中心线的局部地平线（`horizon_distance = 120 m`，剩余不足 `reslice_remaining_distance = 15 m` 时迟滞重切，有界搜索 24 点） | `publish_period_sec = 0.10` | 探索圈 6.0 m/s、比赛圈上限 13.0 m/s（停车前），`min_velocity = 3.0`，曲率限速 a=4.0 |
| `SKIDPAD` | 固定八字几何（半径 9.125、每圈 72 点、交叉点 x=15、y=0）或 U-turn 测试替身 | 随 mission_state（10 Hz）重发 | 7.5 m/s |
| `ACCELERATION` | 固定直线（入口 0、制动/停止点按赛道配置），可选锥桶方向锚 `use_cone_direction` | 10 Hz 重发 | 25.0 m/s（MPC 侧按 `max_speed` 截断） |
| `EBS_TEST` | 固定直线（入口 0.3、测速点 25、停止点 35） | 10 Hz 重发 | 12.0 m/s |
| `INSPECTION` | **不生成路径**（控制层自己走正弦转向） | — | — |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A3%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%9B%BA%E5%AE%9A%E7%9B%B4%E7%BA%BF%EF%BC%88%E5%85%A5%E5%8F%A3%200%E3%80%81%E5%88%B6%E5%8A%A8%2F%E5%81%9C%E6%AD%A2%E7%82%B9%E6%8C%89%E8%B5%9B%E9%81%93%E9%85%8D%E7%BD%AE%EF%BC%89%EF%BC%8C%E5%8F%AF%E9%80%89%E9%94%A5%E6%A1%B6%E6%96%B9%E5%90%91%E9%94%9A%20%22%7D%2C%7B%22insert%22%3A%22use_cone_direction%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

**速度规划**（`TRACKDRIVE` 核心）：重采样（0.5 m）补端点后做三遍三点平滑（端点固定，只在这一处平滑），先算有符号曲率 `κ`，按 `v = sqrt(a_lat/|κ|)` 限速，再与 `max_velocity` 取小、与 `min_velocity` 取大；随后叠三层帽子——起步限速（前 5 m 内 3.0 m/s）、短中心线/低置信度（`degraded_velocity = 3.0`）、置信度线性插值（`slow_threshold 0.45 ~ full_threshold 0.75`）。有符号 `κ` 写入每个航点的 `twist.angular.z` 供 MPC 直接使用（固定几何路径在生成后统一计算一次）；`linear.x` 是唯一目标速度来源。

**Trackdrive 终圈停车**：仅当正式 `/system/lap_count` 达到 `MissionState.trackdrive_finish_laps` 后，固定过线位置在冻结中心线上的投影，以此为弧长零点，停止滚动重切。沿前进方向从 `trackdrive.anchor.brake=0.0 m` 到 `trackdrive.anchor.stop=25.0 m` 线性插值速度平方，保留曲率限速，允许低于巡航 `min_velocity`，末点速度为零。停车点不随车移动。

**参考时效**：只用有效位姿锚定、匹配和更新进度；在线局部路径沿用源戳，拒收异常中心线后不得给旧路径改戳。静态地图、冻结全局线、已确定的固定赛项几何和圈次事件不按连续流超时；生成新控制参考仍需任务、定位和进度有效。保留加速方向拟合 1 s 观测窗。

**固定路径关键设计**：`*_path_ready` 标志确保固定几何**只在启动时转换一次**，之后车怎么动都不重算终点——否则加速赛的终点会随定位漂移一起漂。

***

### 2.11 `controller`（50 Hz）

| 方向 | 话题 | 说明 |
| --- | --- | --- |
| 订阅 | `/localization/pose` | 位姿 |
| 订阅 | `/chcnav/velocity` | 纵向速度（用于 PID 反馈） |
| 订阅 | `/planning/final_waypoints` | 航点 |
| 订阅 | `/system/mission_state` | 赛项参数切换、状态门控、Trackdrive 完赛圈数门槛 |
| 订阅 | `/system/lap_count` | 正式圈数，与终端停车路径共同决定是否跟踪停车目标 |
| 订阅 | 收发 | `/system/emergency`（latched） | 急停；仅上报首次本地故障 |
| 发布 | `/control/command` | `Command{speed, angle, throttle_brake}` |
| 发布 | `/system/mission_complete` | `Bool` |
| 发布 | `/control/target_viz` | `path` 路径箭头（按 MPC 处理后速度着色）+ `prediction` 预测 + `matched` 匹配点 |
| 发布（台架） | `/control/brake_bench/target` | `UInt8` |

**要点（五维 LTV-MPC）**

- 三个跑动赛项与 EBS 共用同一个五维 LTV-MPC：状态 `[X, Y, yaw, vy, vx]`（map 位置/航向 + 车体横向/纵向速度），输入 `[前轮转角 δ(rad), 纵向加速度 ax(m/s²)]`；沿参考以 `dt = 0.1 s`、`horizon = 10` 线性化，构造带增量惩罚的凸 QP，用缩放 ADMM + Eigen LDLT 求解，约束覆盖转角/转角速率、加速度/加加速度与 `max_speed`。轨迹追踪与路径末端的可减速性由参考构建器的前后向速度可行性 pass 负责（`max_accel` / `min_accel`）。
- 参考匹配：`MpcReferenceBuilder` 在 `projection_window = 8 m` 内按航向门限 `heading_gate = 1.4 rad` 投影取单调进度 `s`；曲率优先读航点 `twist.angular.z` 透传的有符号 κ，缺失（`|κ| ≤ 1e-6`）时回退 `curvature_window` 差分。
- 参数：顶层 `mpc.*` 为四赛项共用基线，`<赛项>.mpc.*` 只写差异键；`max_steer` / `max_steer_rate` 由 `vehicle.max_steer_angle` 与 `control.max_steering_rate_deg_s` 派生。启动时扫描参数 overrides，未知 MPC 键或残留 `pure_pursuit` 键直接抛异常。
- 纵向：MPC 输出的 `ax` 按控制周期积分成速度请求（相对实测速度受 `mpc.actuation.speed_error_limit` 与 `max_speed` 约束），再经各赛项速度 PID 转为驱动/制动开度；转角直接以度下发，`TwistFilter` 仅用于 `INSPECTION`。
- 失败策略：无效参考禁正驱动；单次求解失败纵向中位，短时保持最近有效转角并按原限制限幅，无历史归中。连续 0.5 s 无有效解上报控制故障，仅成功求解重置计时；可视化只对 `prediction` 发 `DELETEALL`，保留上一帧 `path`/`matched`。
- 可视化：控制侧按 `visualization.publish_rate_hz = 10 Hz` 节流发布 `/control/target_viz`（仅成功解时刷新 `path` 箭头与匹配点）；规划侧不再发布 `/planning/final_waypoints_viz`，最终路径统一在控制侧绘制。
- `INSPECTION`：不读航点，按 `inspection.throttle / steer_amplitude / steer_period / duration` 自走正弦；
- 普通驾驶每周期检查状态、定位、速度和最终路径。首次等待必需路径最多 `mpc.reference.path_timeout`（默认 0.5 s），期间禁驱，空路径、无效路径和重放不续期。超时独立上报，不等任务机响应。
- 收到急停事件、`EMERGENCY` 或本地确认故障时，清 PID/MPC 请求，绕过 PID 直接发**一次**带当前戳的 `speed=angle=throttle_brake=0`，随后所有入口停发。中位不是制动；紧急制动由 VCU 执行，正常 PID 制动、赛项停车和 `FINISH` 完成信号保留。
- `TRACKDRIVE` 仅在正式圈数达标且收到有效零速末端停车路径后跟踪停车目标，普通局部路径末点不作终点。行驶中允许补油，速度 PID 不变。末点位置容差 1.0 m，停稳速度阈值 0.1 m/s；若在有效停车段内提前停稳，不再起步追末点，连续停稳 0.5 s 也可完成。与其他赛项共用 `/system/mission_complete` 上报。

***

### 2.12 `mission_manager`（737 行，唯一状态机）

**发布**

| 话题 | 频率 / QoS | 作用 |
| --- | --- | --- |
| `/system/mission_state` | 10 Hz | 全局状态与模式广播；`MissionState` 末尾追加 `uint32 trackdrive_finish_laps`，由任务机统一下发 |
| `/system/devices_inspection` | 1 Hz | 自检结论（`ok` + 失败项列表） |
| `/system/emergency` | 事件 + latched | 急停 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A3%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E8%87%AA%E6%A3%80%E7%BB%93%E8%AE%BA%EF%BC%88%22%7D%2C%7B%22insert%22%3A%22ok%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%E5%A4%B1%E8%B4%A5%E9%A1%B9%E5%88%97%E8%A1%A8%EF%BC%89%5Cn%22%7D%5D%7D%5D%7D-->

**订阅**：`/mapping/cone_map`、`/system/emergency`（自己发也自己收，幂等）、`/system/mission_mode_cmd`、`/system/start_command`、`/system/mission_complete`、`/system/lap_count`、`/planning/global_centerline_ready`、`/system/localization_ready`，以及启用的心跳：`/rslidar_points`、`/chcnav/gnss_status`、`/zed/zed_node/rgb/image_rect_color`。顶层仿真覆盖雷达为 `/hesai/pandar`、`check_camera=false`。

**状态推进条件（源码级）**

| 迁移 | 必要条件 |
| --- | --- |
| `IDLE→READY` | 雷达心跳 + 定位 ready + GNSS 状态正常 |
| `READY→EXPLORE` | 已选模式 + 新鲜定位 ready 和 GNSS=4 + GO（用后即清） |
| `→INSPECTION` | 模式 = inspection 且收到 GO（IDLE 也放行） |
| `EXPLORE→MAPPING_DONE` | `cone_map.is_closed == true` 且模式 = TRACKDRIVE |
| `MAPPING_DONE→RACE` | 地图闭环 + 地图质量 + `global_centerline_ready` + 新鲜定位 ready + `lap_count ≥ 1` + 新鲜 GNSS=4 |
| `RACE→FINISH` | 收到 `/system/mission_complete=true` 且复核 `lap_count ≥ trackdrive_finish_laps`（默认 3）；停车期间仍为 `RACE`，进入 `FINISH` 后 CAN 置完成位、轨迹记录结束 |
| `任意→EMERGENCY` | `/system/emergency` 置位，或自检失败 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A4%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22cone_map.is_closed%20%3D%3D%20true%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E4%B8%94%E6%A8%A1%E5%BC%8F%20%3D%20TRACKDRIVE%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A5%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%9C%B0%E5%9B%BE%E9%97%AD%E7%8E%AF%20%2B%20%E5%9C%B0%E5%9B%BE%E8%B4%A8%E9%87%8F%20%2B%20%22%7D%2C%7B%22insert%22%3A%22global_centerline_ready%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%E5%AE%9A%E4%BD%8D%E5%9C%A8%E6%97%B6%E9%99%90%E5%86%85%E4%B8%94%E7%BD%AE%E4%BF%A1%E5%BA%A6%20%E2%89%A5%200.45%20%2B%20%22%7D%2C%7B%22insert%22%3A%22lap_count%20%E2%89%A5%201%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20GNSS%20%E6%AD%A3%E5%B8%B8%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fsystem%2Femergency%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%BD%AE%E4%BD%8D%EF%BC%8C%E6%88%96%E8%87%AA%E6%A3%80%E5%A4%B1%E8%B4%A5%5Cn%22%7D%5D%7D%5D%7D-->

任务机消费地图源给出的 `ConeMap.quality_ok` 和定位管理给出的正式圈次，完成圈数及自检周期只读 [mission_manager.yaml](../ros2_ws/src/system/mission_manager/config/mission_manager.yaml)。

**定位管理的圈数判定**：首次进入 `TRACKDRIVE` 时用车位姿建立参考点；只有满足以下全部才计一圈——
距离起点 ≥ `lap_arm_distance(10 m)` 才"解锁"；沿参考朝向纵向分量由负变正；横向偏移 ≤ `lap_line_half_width(4 m)`；累计里程 ≥ `lap_min_distance(30 m)`；单圈时长 ≥ `10 s`；航向误差 ≤ 75°。单帧位姿跳变 > 5 m 不计入里程。

**自检与授权**：启动宽限 4 s、自检发布周期 1 s；普通驾驶（`EXPLORE/MAPPING_DONE/RACE`）由输入回调和 100 ms 状态周期检查，不等下轮自检，跨状态不重置计时。异常立即撤销许可，Controller 和 CAN 接口都必须收到新鲜 true 才可正驱动，不解析 `description`。恢复须有新有效控制，禁止重放旧请求。许可流断流 0.5 s 按状态失联处理；收到 false 本身不启动急停倒计时，不缩短 GNSS 的 2 s 窗口。

各故障源仅首次上报本地故障，不转发收到的急停。任务机锁存 `EMERGENCY`，撤销 GO 和许可，发布一次自检失败，此后不再报成功。

***

### 2.13 `can_interface`（766 行，ROS ↔ CAN）

**执行器侧通信全部在这里**，是算法与整车的唯一接口。

**CAN 报文**

| ID | 方向 | 周期 | 内容 |
| --- | --- | --- | --- |
| `0x210` | 工控机→VCU | 100 ms 保活 | 标准帧 `DLC=8`：`S1` 纵向、`S2` 横向、`S3` 上线、`S4` 任务完成 |
| `0x301` | 工控机→VCU | 50 ms | 上线心跳，`DLC=1`，`Data[0]=0x01/0x00` |
| `0x501` | VCU→工控机 | 事件 | 任务模式：`2=accel, 3=trackdrive, 4=skidpad, 5=ebs, 6=inspection, 1=有人驾驶(忽略)` |
| `0x211` | VCU→工控机 | 事件 | 整车状态，`Byte1` 由 `7→8` 表示无人自检完成 |
| `0x1E4` | RES→工控机 | 事件 | `0x10` 急停、`0x11` 遥控器上线、`0x13` 发车按钮 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A3%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E6%8E%A7%E5%88%B6%E5%B8%A7%EF%BC%9A%22%7D%2C%7B%22insert%22%3A%22S1%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%BA%B5%E5%90%91%E3%80%81%22%7D%2C%7B%22insert%22%3A%22S2%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%A8%AA%E5%90%91%E3%80%81%22%7D%2C%7B%22insert%22%3A%22S3%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E4%B8%8A%E7%BA%BF%E3%80%81%22%7D%2C%7B%22insert%22%3A%22S4%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E4%BB%BB%E5%8A%A1%E5%AE%8C%E6%88%90%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A4%2C%22col%22%3A3%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E6%95%B4%E8%BD%A6%E7%8A%B6%E6%80%81%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22Byte1%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%94%B1%20%22%7D%2C%7B%22insert%22%3A%227%E2%86%928%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E8%A1%A8%E7%A4%BA%E6%97%A0%E4%BA%BA%E8%87%AA%E6%A3%80%E5%AE%8C%E6%88%90%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A5%2C%22col%22%3A3%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%220x10%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%80%A5%E5%81%9C%E3%80%81%22%7D%2C%7B%22insert%22%3A%220x11%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%81%A5%E6%8E%A7%E5%99%A8%E4%B8%8A%E7%BA%BF%E3%80%81%22%7D%2C%7B%22insert%22%3A%220x13%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%8F%91%E8%BD%A6%E6%8C%89%E9%92%AE%5Cn%22%7D%5D%7D%5D%7D-->

**定标**（写死，不可配）

- 纵向 `S1`：0~65535，`32767 = 0`；制动半段跨度 32767（越小制动越大），驱动半段跨度 32768。
- 横向 `S2`：`32767 = 回正`；**左为小值**（`0 = 满左`），右为大值。因此 `angle > 0`（autoware 左正）时 `S2 < 32767`——`scaleLateral` 里那个 `-x·span` 的负号就是这个作用。
- 字节序：**大端（Motorola）**，`data[0..1] = S1`，`data[2..3] = S2`。

**发车保险 `go_gate`**（这条最容易踩）

```
0x211 Byte1 出现 7→8  ──等待 5.0 s──►  才把 0x1E4 的 0x13 转成 /system/start_command
```

此前的 GO **直接丢弃、不挂起、不重放**（代码注释明确写了），`stale_sec = 1.0` 内没收到 `0x211` 就关门。台架 VCU 不发 `0x211` 时可置 `go_gate.enabled = false`。

**其他机制**

- **模式保活**：VCU 的档位是"电平"信号（一直重发同一值），而 ROS 侧只在变化沿转发一次；若 `mission_manager` 晚启动就永远收不到 → 以 `mode_repeat_period_sec = 1.0 s` 周期重发当前档位。
- **模式缓存**：`/run/zlgcan_bridge` 目录保存桥会话的当前档位，`bootstrap_wait_sec = 2.0 s` 内恢复；**只恢复模式，不恢复 GO/急停**。
- **发送门控**：首次自检通过前不发 `0x210`，心跳从启动即发。普通模式每次发送前及轮询时独立检查任务、许可与有效控制，未进入驾驶或许可缺失、过期、为 false 时禁止正驱动，清除不合法请求。
- **急停**：RES `0x1E4=0x10`、自检失败、急停话题、`EMERGENCY` 或本地确认超时立即锁存，禁普通发送并清缓存，立即发 `0x301=0`。仅已开控制发送门时发一次中位离线 `0x210`（`7F FF 7F FF 00 00 00 00`），此后停发 `0x210`，每 50 ms 继续发 `0x301=0`。中位帧发送失败、再次自检成功、GO 或迟到控制均不解锁。CAN 与 Controller 各自首次获知时执行一次，不依赖 DDS 跨话题顺序。
- **例外**：`receive_only` 零发送；手动记录不发车；车检不强加路径、定位门槛；制动台架保留专用联锁和中位保护，不启用直发电机。上述 GO 等待为实车门控；仿真仅模拟 VCU 等待 5 s。

***

## 三、模块间通信详解

### 3.1 消息契约（字段级）

| 消息 | 关键字段 | 约定 |
| --- | --- | --- |
| `MissionState` | `state`、`mission_mode`、`localization_mode`、`description`、`brake_bench_mode` | 三个枚举相互独立；`state` 管流程，`mission_mode` 管算法参数，`localization_mode` 兼容回显定位管理的选择 |
| `Cone` | `position`、`color(0~4)`、`confidence` | 颜色常量全局统一：RED0/YELLOW1/BLUE2/ORANGE3/UNKNOWN4 |
| `ConeArray` | `header.frame_id` | 三段（雷达→融合）全程都是**传感器系**（`rslidar`）；只有 `ConeMap` 才换到 `map` |
| `ConeMap` | `red/blue/yellow/orange/unknown_cones`、`is_closed` | 按颜色分桶（不是一维数组），下游要按桶取；`frame_id` 固定 `map` |
| `CameraConeDetection` | `bbox_xyxy`、`color_probabilities[5]`、`position_valid`+`position`+`covariance` | 像素指**校正后左目图**；颜色顺序与 `Cone` 一致 |
| `Command` | `speed`、`angle`、`throttle_brake` | `angle` 正=左（autoware 约定）；`throttle_brake ∈ [-1, 1]` |
| `Lane` / `Waypoint` | `PoseStamped pose` + `TwistStamped twist` | 目标速度藏在 `twist.linear.x` 里 |
| `DevicesInspection` | `ok`、`failures[]` | 只用于上报，`can_interface` 映射到 `S3` |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E4%B8%89%E4%B8%AA%E6%9E%9A%E4%B8%BE%E7%9B%B8%E4%BA%92%E7%8B%AC%E7%AB%8B%EF%BC%9B%22%7D%2C%7B%22insert%22%3A%22state%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%AE%A1%E6%B5%81%E7%A8%8B%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22mission_mode%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%AE%A1%E7%AE%97%E6%B3%95%E5%8F%82%E6%95%B0%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22localization_mode%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%AE%A1%E5%AE%9A%E4%BD%8D%E6%BA%90%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A3%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E4%B8%89%E6%AE%B5%EF%BC%88%E9%9B%B7%E8%BE%BE%E2%86%92%E8%9E%8D%E5%90%88%EF%BC%89%E5%85%A8%E7%A8%8B%E9%83%BD%E6%98%AF%22%7D%2C%7B%22insert%22%3A%22%E4%BC%A0%E6%84%9F%E5%99%A8%E7%B3%BB%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%88%22%7D%2C%7B%22insert%22%3A%22rslidar%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%89%EF%BC%9B%E5%8F%AA%E6%9C%89%20%22%7D%2C%7B%22insert%22%3A%22ConeMap%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%89%8D%E6%8D%A2%E5%88%B0%20%22%7D%2C%7B%22insert%22%3A%22map%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A4%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E6%8C%89%E9%A2%9C%E8%89%B2%E5%88%86%E6%A1%B6%EF%BC%88%E4%B8%8D%E6%98%AF%E4%B8%80%E7%BB%B4%E6%95%B0%E7%BB%84%EF%BC%89%EF%BC%8C%E4%B8%8B%E6%B8%B8%E8%A6%81%E6%8C%89%E6%A1%B6%E5%8F%96%EF%BC%9B%22%7D%2C%7B%22insert%22%3A%22frame_id%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%9B%BA%E5%AE%9A%20%22%7D%2C%7B%22insert%22%3A%22map%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A5%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%83%8F%E7%B4%A0%E6%8C%87%22%7D%2C%7B%22insert%22%3A%22%E6%A0%A1%E6%AD%A3%E5%90%8E%E5%B7%A6%E7%9B%AE%E5%9B%BE%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%9B%E9%A2%9C%E8%89%B2%E9%A1%BA%E5%BA%8F%E4%B8%8E%20%22%7D%2C%7B%22insert%22%3A%22Cone%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E4%B8%80%E8%87%B4%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A6%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22angle%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%AD%A3%3D%E5%B7%A6%EF%BC%88autoware%20%E7%BA%A6%E5%AE%9A%EF%BC%89%EF%BC%9B%22%7D%2C%7B%22insert%22%3A%22throttle_brake%20%E2%88%88%20%5B-1%2C%201%5D%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A0%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22Lane%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2F%20%22%7D%2C%7B%22insert%22%3A%22Waypoint%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22PoseStamped%20pose%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2B%20%22%7D%2C%7B%22insert%22%3A%22TwistStamped%20twist%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E7%9B%AE%E6%A0%87%E9%80%9F%E5%BA%A6%E8%97%8F%E5%9C%A8%20%22%7D%2C%7B%22insert%22%3A%22twist.linear.x%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%87%8C%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A8%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%8F%AA%E7%94%A8%E4%BA%8E%E4%B8%8A%E6%8A%A5%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22can_interface%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%98%A0%E5%B0%84%E5%88%B0%20%22%7D%2C%7B%22insert%22%3A%22S3%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

### 3.2 话题总表

| 话题 | 类型 | 发布者 | 订阅者 | 频率 | QoS |
| --- | --- | --- | --- | --- | --- |
| `/rslidar_points` | `PointCloud2` | rslidar_sdk | lidar_detection、kiss_icp、ndt、fusion(guided)、mission(心跳) | 10 Hz | reliable volatile，队列 1~5 |
| `/perception/lidar/cones_raw` | `ConeArray` | lidar_detection | detection_fusion | 10 Hz | 默认 10 |
| `/perception/camera/cones` | `CameraConeDetectionArray` | stereo_adapter | detection_fusion | 随图像帧率 | 默认 |
| `/perception/camera/camera_info` | `CameraInfo` | stereo_adapter | detection_fusion | 随图像 | 默认 |
| `/perception/fused/cones` | `ConeArray` | detection_fusion | cone_map_builder（remap） | 10 Hz | 默认 |
| `/mapping/cone_map` | `ConeMap` | cone_map_builder 或顶层仿真的 track_truth_map_publisher（二选一） | boundary_detector、mission_manager | 建图 5 Hz | 默认 |
| `/planning/centerline` | `Lane` | boundary_detector | path_generator | 随地图 5 Hz | 默认 |
| `/planning/global_centerline_ready` | `Bool` | boundary_detector | path_generator、**mission_manager** | 事件 | **latched** |
| `/planning/path_confidence` | `Float32` | boundary_detector | path_generator | 事件 | **latched** |
| `/planning/final_waypoints` | `Lane` | path_generator | controller | 循迹 10 Hz / 固定 10 Hz | 默认 |
| `/localization/pose` | `PoseStamped` | localization_manager | boundary、path_gen、controller、cone_map_builder、mission_manager | 50 Hz | 默认 |
| `/system/localization_ready` | `Bool` | localization_manager | path_generator、mission_manager | 50 Hz | 默认 |
| `/system/localization_confidence` | `Float32` | localization_manager | path_generator、mission_manager | 50 Hz | 默认 |
| `/control/command` | `Command` | controller | can_interface、path_generator(记录) | **50 Hz** | 默认 |
| `/system/mission_state` | `MissionState` | mission_manager | **所有节点** | **10 Hz** | 默认 |
| `/system/lap_count` | `UInt32` | localization_manager | mission_manager、地图源、path_generator、controller | 事件 | **latched** |
| `/system/devices_inspection` | `DevicesInspection` | mission_manager | can_interface | 1 Hz，失败一次 | 默认 |
| `/system/emergency` | `Bool` | mission_manager、can_interface、controller | controller、mission_manager、can_interface | 首次本地故障 | reliable、transient_local、深度 1 |
| `/system/mission_mode_cmd` | `String` | can_interface | mission_manager | 1 Hz 保活 | 默认 |
| `/system/start_command` | `Bool` | can_interface | mission_manager | 事件（不重放） | 默认 |
| `/system/mission_complete` | `Bool` | controller | mission_manager | 事件 | 默认 |
| `/chcnav/odometry` | `Odometry` | CHC 驱动或模拟 INS | EKF(odom1)、sanitizer、localization_manager | ~50 Hz | 默认 |
| `/chcnav/velocity` | `TwistStamped` | CHC 驱动 | controller、path_gen(记录) | ~50 Hz | 默认 |
| `/odometry/filtered` | `Odometry` | EKF | localization_manager、map_saver | 50 Hz | 默认 |
| `/kiss/odometry_sanitized` | `Odometry` | sanitizer | EKF(odom0) | 10 Hz | 默认 |

### 3.3 三条"非显而易见"的通信关系

**① `mission_state` 是广播总线，不是点对点指令**

它同时承担三种语义：流程状态、赛项参数（用哪套增益）、定位模式回显、可视化标注。任何模块只要读错一次 `mission_mode` 就会用错整套参数。修改它的枚举必须全仓库同步。

**② `global_centerline_ready` 一个信号、三个消费者**

- `path_generator`：决定能不能从"局部在线中心线"切到"全局冻结中心线"；
- `mission_manager`：作为 `MAPPING_DONE→RACE` 的必要条件之一；
- 可视化/调试：判断地图是否已冻结。

发布者是 `boundary_detector`，但**它什么时候置真，取决于地图质量与几何闭合**——所以这条线实际串起了"建图 → 规划 → 状态机"三段。

**③ 规划→控制有一条隐藏的"质量反馈"，但不回传状态机**

`/planning/path_confidence` 只被 `path_generator` 用来压速度帽（< 0.45 直接降到 1.0 m/s），**不上报 `mission_manager`**。也就是说：中心线变差时车会自己变慢，但状态机不知道路变差了。这是有意的分工——安全由速度兜底，流程由地图质量门兜底。

### 3.4 QoS 与 latched 语义（为什么这么设计）

| 话题 | QoS | 原因 |
| --- | --- | --- |
| `/system/lap_count` | `transient_local` | 建图/规划可能晚启动，必须先拿到当前圈数才能判断闭环/限速 |
| `/system/emergency` | `transient_local` | 急停是**状态**而非事件；晚启动的控制节点必须立刻知道已经急停 |
| `/planning/global_centerline_ready` / `path_confidence` | `transient_local` | 一次性结论，晚到的订阅者不能因为错过那一次发布就永远等待 |
| `/rslidar_points` | `KeepLast(1)` | 点云只关心最新帧，历史帧无意义且占内存 |
| `/system/start_command` | 默认（volatile）**故意不 latched** | GO 是**一次性动作**，绝不能因为节点重启被重放——重放等于车辆自己冲出去 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A3%2C%22col%22%3A0%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fplanning%2Fglobal_centerline_ready%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%2F%20%22%7D%2C%7B%22insert%22%3A%22path_confidence%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

### 3.5 TF 树与坐标系

```
map ──?──► odom ──(EKF, 50 Hz)──► base_link ──► rslidar
                                        └────► zed camera (静态外参)
```

- `kiss_icp` 的 `publish_odom_tf = false`，**不抢 TF**；
- EKF 的 `world_frame = odom`，是 `odom→base_link` 的唯一发布者；
- **仓库自有代码里没有任何 `map→odom` 广播者**（自建包中无 `sendTransform`/`StaticTransformBroadcaster`；唯一的 TF 发布者是子模块 `robot_localization`，它只发 `odom→base_link`）。`localization_manager` 只是把 EKF 位姿的 `frame_id` **改写成 `"map"`**，并没有做变换。所以运行时的约定是：**`map ≡ odom`，原点就是 EKF 启动那一刻的车位姿**。
- 结果：`cone_map_builder` 的 `lookupTransform("map", "rslidar")` 必须依赖外部 launch 提供 `map→odom`（identity 静态变换，或 ZED 的 `publish_map_tf`）。**部署时若漏了这一步，建图会一直卡在"TF lookup failed"，地图永远不发布**——这是最容易漏的启动项。
- 融合用的静态外参在 `calibration` yaml 里，launch 断言雷达 frame 必须叫 `rslidar`。

### 3.6 端到端时序（独立感知建图链路）

下图为正常流程，正开度必须同时满足任务状态、定位、速度和路径有效。顶层仿真由 `track_truth_map_publisher` 唯一发布 `/mapping/cone_map`，不经过图中的检测、融合和建图。

```
RES 按 GO
  │ 0x1E4 (0x13 上升沿)
  ▼
can_interface ──/system/start_command──► mission_manager
                                            │ 条件满足
                                            ▼
                                     READY → EXPLORE
                                            │ /system/mission_state
        ┌───────────────────────────────────┼─────────────────────────┐
        ▼                                   ▼                         ▼
  lidar/camera 检测启动              localization(EKF) 输出       controller 开始按
        │                                   │                    final_waypoints 出指令
        ▼                                   │                         │ 50 Hz
  fusion ──/perception/fused/cones──► cone_map_builder              ▼
                                            │ 5 Hz            can_interface ──0x210──► VCU
                                            ▼
                                    /mapping/cone_map
                                            ▼
                                    boundary_detector ──/planning/centerline──► path_generator
                                                                                    │
                                            lap_count ≥ 1 + is_closed ──────────────┤
                                                                                    ▼
                                                                            MAPPING_DONE → RACE
```

一个典型控制环的延迟预算：点云 100 ms（10 Hz）→ 检测 ~20 ms → 融合 30 ms（sync slop）→ 建图 200 ms（5 Hz 发布）→ 中心线 ~5 ms → 规划 100 ms → 控制 20 ms → CAN 100 ms（0x210 周期）≈ **单程 0.4~0.5 s**。该估算不适用于真值地图仿真，也不是动态输入的超时宽限。

### 3.7 普通驾驶时效与失效链路

带 Header 的动态输入用 ROS 时间检查采样年龄，拒绝非法、零、过期或超前超过 50 ms 的戳，小幅超前按年龄 0。重复、倒序和坏帧不续期。断流、启动宽限和持续故障用单调时钟独立定期检查，ROS 时间暂停仍生效；源年龄或接收间隔任一超限即失效，从最后有效输入计，不叠加宽限。无 Header 的 Bool/UInt8 分记最后接收及有效值。时间跳变后重建定位、进度和许可，不清锁存；显式撤权和急停优先。

| 失效 | 第一道防线 | 第二道防线 | 最终结果 |
| --- | --- | --- | --- |
| 已启用传感器断流、GNSS 非 4 | 发现异常立即禁正驱动 | `sensor_timeout_sec=2.0 s`，重复非 4 不续期 | FSD 退出，VCU 紧急制动 |
| 定位跳变 | `cone_map_builder` 暂停建图 | `sanitizer` 拒增量 | 地图不变差 |
| 定位不可用 | ready=false 立即禁正驱动 | 连续 false 或断流 0.5 s | 任务机锁存急停 |
| 位姿、速度或最终路径无效 | Controller 禁正驱动 | 0.5 s | 独立退出并上报 |
| 中心线差 | `path_confidence` 压速度帽 | `degraded_velocity = 1.0` | 慢速通过 |
| 地图质量差 | `ConeMap.quality_ok=false` | 阻止 `MAPPING_DONE→RACE` | 不进比赛圈 |
| 任务状态或许可流中断、有效控制断流 | CAN 接口独立监测 | 0.5 s 锁存上报 | 清缓存并按 2.13 退出 |
| 模拟 VCU 心跳或控制监控 | 首次 `0x301=1` 前 0 仅表示未上线，禁 GO 和驱动 | 上线后 0 立即锁存，心跳及 GO 后有效控制各限 0.5 s，非法帧不续期 | 模拟 VCU 立即制动，车辆端另监控执行器断流 0.5 s |
| 桥进程崩溃 | `mode_cache` 恢复档位 | GO 不恢复（需重按） | 不会自发车 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22mission_manager%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%BF%83%E8%B7%B3%202%20s%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A1%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E2%86%92%20%22%7D%2C%7B%22insert%22%3A%22EMERGENCY%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A1%2C%22col%22%3A3%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22controller%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E8%BE%93%E5%87%BA%E4%B8%AD%E4%BD%8D%EF%BC%88%E7%BA%B5%E5%90%91%2032767%EF%BC%89%EF%BC%8CRES%20%E7%A1%AC%E4%BB%B6%E9%93%BE%E8%B7%AF%E5%88%B6%E5%8A%A8%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A2%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E2%86%92%20%22%7D%2C%7B%22insert%22%3A%22EMERGENCY%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A3%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22cone_map_builder%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%9A%82%E5%81%9C%E5%BB%BA%E5%9B%BE%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A3%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22sanitizer%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%8B%92%E5%A2%9E%E9%87%8F%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A4%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22localization_manager%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%BD%AE%20%22%7D%2C%7B%22insert%22%3A%22ready%3Dfalse%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A4%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22path_generator%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%99%8D%E9%80%9F%2F%E5%81%9C%E8%BD%A6%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A5%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22path_confidence%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%8E%8B%E9%80%9F%E5%BA%A6%E5%B8%BD%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A6%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22coneMapQualityPasses%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%8D%A1%20%22%7D%2C%7B%22insert%22%3A%22MAPPING_DONE%E2%86%92RACE%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22can_interface%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%8C%81%E7%BB%AD%E9%87%8D%E5%8F%91%E6%9C%80%E5%90%8E%E4%B8%80%E6%9D%A1%20%22%7D%2C%7B%22insert%22%3A%22Command%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A8%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22mode_cache%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%81%A2%E5%A4%8D%E6%A1%A3%E4%BD%8D%5Cn%22%7D%5D%7D%5D%7D-->

***

## 四、配置一致性检查清单（实车启动前逐条核对）

模拟 VCU 的停车结果不能替代实车验证。部署前须由实车 VCU 侧核对 `0x301=0`、心跳丢失、停发 `0x210` 和 RES 急停时的制动与锁存行为。

| 检查项 | 期望 | 出错后果 |
| --- | --- | --- |
| `lidar_detection` 输出名 | `/perception/lidar/cones_raw` | 与 fusion 一致；但 `cone_map_builder` 默认订阅 `/perception/lidar/cones`，**必须 remap**，否则建图收不到任何锥桶 |
| `steer.max_steer_angle` | `28.0`，与 `controller.vehicle.max_steer_angle` 相同 | 转角比例错，车辆画龙或转不到位 |
| `go_gate.enabled` | 实车 true / 台架 false | 实车关掉会绕过 5 s 自检等待 |
| 0x211 状态帧 | VCU 必须发，且能出现 7→8 | 不发则 GO 永远被丢 |
| 0x301 心跳 | 必须发，`DLC=1` | 不发则 VCU 判工控机离线 |
| `map→odom` TF | 外部 launch 提供 | 缺失则建图完全不工作 |
| `use_ndt_race_localization` | 当前 `false` | 置 true 需同时确认 `/ndt/map_ready` 与地图 PCD 存在 |
| `assign_colors` | 融合链路下应为 `false` | 置 true 会与融合层的颜色投票互相覆盖 |
| `fuse_positions` | `false` | 置 true 后位置信相机，20 m 外精度会明显变差 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A0%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22lidar_detection%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E8%BE%93%E5%87%BA%E5%90%8D%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A1%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E4%B8%8E%20fusion%20%E4%B8%80%E8%87%B4%EF%BC%9B%E4%BD%86%20%22%7D%2C%7B%22insert%22%3A%22cone_map_builder%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%BB%98%E8%AE%A4%E8%AE%A2%E9%98%85%20%22%7D%2C%7B%22insert%22%3A%22%2Fperception%2Flidar%2Fcones%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22%E5%BF%85%E9%A1%BB%20remap%22%2C%22attributes%22%3A%7B%22bold%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%E5%90%A6%E5%88%99%E5%BB%BA%E5%9B%BE%E6%94%B6%E4%B8%8D%E5%88%B0%E4%BB%BB%E4%BD%95%E9%94%A5%E6%A1%B6%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A2%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%2228.0%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%EF%BC%8C%E4%B8%8E%20%22%7D%2C%7B%22insert%22%3A%22controller.vehicle.max_steer_angle%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E7%9B%B8%E5%90%8C%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A6%2C%22col%22%3A0%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22map%E2%86%92odom%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20TF%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%BD%93%E5%89%8D%20%22%7D%2C%7B%22insert%22%3A%22false%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A7%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E7%BD%AE%20true%20%E9%9C%80%E5%90%8C%E6%97%B6%E7%A1%AE%E8%AE%A4%20%22%7D%2C%7B%22insert%22%3A%22%2Fndt%2Fmap_ready%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E4%B8%8E%E5%9C%B0%E5%9B%BE%20PCD%20%E5%AD%98%E5%9C%A8%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A8%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E8%9E%8D%E5%90%88%E9%93%BE%E8%B7%AF%E4%B8%8B%E5%BA%94%E4%B8%BA%20%22%7D%2C%7B%22insert%22%3A%22false%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%5D%7D-->

***

## 五、排障速查

| 现象 | 优先看 | 判断依据 |
| --- | --- | --- |
| 车不动，`mission_state` 停在 IDLE | `/system/mission_state`、`/system/localization_ready`、`/rslidar_points` 频率 | 缺哪个心跳/状态 |
| 收到 GO 但状态不推进 | `/system/start_command` 是否只来一次、`mission_mode` 是否正确 | `go_gate` 是否关了门 |
| 地图一直是空的 | `/perception/fused/cones`、TF `map←odom` | 融合是否有输出、TF 是否通 |
| 地图有锥桶但颜色乱 | `/perception/camera/cones`、`min_color_probability` | 相机是否在出框、概率是否过低 |
| 进不了 RACE | `/planning/global_centerline_ready`、`/mapping/cone_map.is_closed`、`lap_count` | 四个条件缺哪个 |
| 车在赛道中间"抄近路" | `/planning/centerline` 配对宽度、`pairing_distance` | 局部配对是否跨到了另一侧锥桶 |
| 车画龙 | `/control/command.angle`、`max_steering_rate_deg_s` | 限幅是否过小/过大 |
| 发车瞬间冲出去 | `/planning/final_waypoints` 首点、`launch.distance` | 起步限速是否生效 |
| 停车点漂了 | 固定路径 `*_path_ready` 标志 | 是否被重复重算 |

<!--editor-kit-table-meta=%7B%22version%22%3A1%2C%22cells%22%3A%5B%7B%22row%22%3A1%2C%22col%22%3A0%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E8%BD%A6%E4%B8%8D%E5%8A%A8%EF%BC%8C%22%7D%2C%7B%22insert%22%3A%22mission_state%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E5%81%9C%E5%9C%A8%20IDLE%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A1%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fsystem%2Fmission_state%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%E3%80%81%22%7D%2C%7B%22insert%22%3A%22%2Fsystem%2Flocalization_ready%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%E3%80%81%22%7D%2C%7B%22insert%22%3A%22%2Frslidar_points%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%A2%91%E7%8E%87%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A2%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fsystem%2Fstart_command%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%98%AF%E5%90%A6%E5%8F%AA%E6%9D%A5%E4%B8%80%E6%AC%A1%E3%80%81%22%7D%2C%7B%22insert%22%3A%22mission_mode%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%98%AF%E5%90%A6%E6%AD%A3%E7%A1%AE%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A2%2C%22col%22%3A2%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22go_gate%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%98%AF%E5%90%A6%E5%85%B3%E4%BA%86%E9%97%A8%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A3%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fperception%2Ffused%2Fcones%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%E3%80%81TF%20%22%7D%2C%7B%22insert%22%3A%22map%E2%86%90odom%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A6%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fplanning%2Fcenterline%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%85%8D%E5%AF%B9%E5%AE%BD%E5%BA%A6%E3%80%81%22%7D%2C%7B%22insert%22%3A%22lookahead_distance%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A8%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%2Fplanning%2Ffinal_waypoints%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E9%A6%96%E7%82%B9%E3%80%81%22%7D%2C%7B%22insert%22%3A%22launch.distance%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%5Cn%22%7D%5D%7D%2C%7B%22row%22%3A9%2C%22col%22%3A1%2C%22ops%22%3A%5B%7B%22insert%22%3A%22*%22%2C%22attributes%22%3A%7B%22lmkr%22%3A%221%22%7D%7D%2C%7B%22insert%22%3A%22%E5%9B%BA%E5%AE%9A%E8%B7%AF%E5%BE%84%20%22%7D%2C%7B%22insert%22%3A%22*_path_ready%22%2C%22attributes%22%3A%7B%22inlineCode%22%3A%22true%22%7D%7D%2C%7B%22insert%22%3A%22%20%E6%A0%87%E5%BF%97%5Cn%22%7D%5D%7D%5D%7D-->

***

## 六、结论

这套系统的通信骨架是"**一条主干 + 一条广播 + 一条 CAN 回路**"：

- 主干是感知→建图→规划→控制的**单向串联**，每级只依赖上一级的产物，接口就是 4 个消息类型（`ConeArray`、`ConeMap`、`Lane`、`Command`）；
- 广播是 `mission_state`，它在一个 10 Hz 消息里传递流程、赛项、定位源兼容字段和 Trackdrive 完赛圈数门槛，所有节点靠它对齐；
- 回路是 CAN：模式与发车从 VCU/RES 进来，控制帧出去，中间被 `go_gate`、心跳、模式保活三层保护。

真正需要小心的地方不在算法，而在三处**隐式约定**：`map ≡ odom`（顶层仿真发布静态 `map→odom`）、`mission_mode` 即参数集（枚举一改全仓库联动）、latched 话题的"状态 vs 事件"区分（急停要锁存、GO 绝不能锁存）。

> （注：部分内容由豆包 AI 生成）

## 七、模块运维补充

以下内容迁移自各模块 README，作为本文件的补充；模块目录下不再单独维护 README。

### 7.1 `wuta_msgs`

| 消息 | 关键字段 |
| --- | --- |
| `Cone` | `position`（传感器或 map 系）、`color`（uint8）、`confidence`（0~1） |
| `ConeArray` | `header`（时间戳 + 传感器 frame）、`cones` |
| `ConeMap` | `header`（frame_id=map）、`red_cones`（起终区）、`blue_cones`（左边界）、`yellow_cones`（右边界）、`orange_cones`（起终线）、`unknown_cones`、`is_closed`、`quality_ok` |
| `MissionState` | `state`、`localization_mode`、`description` |

### 7.2 `controller` / `can_interface`

- 临时状态：工控机直发制动电机的路径以 `WUTA_DIRECT_BRAKE_PAUSED` 标记停用（含 NMT 0x000、0x603 初始化/参数/启动/停止/异常/析构及应答解析）；`target=2` 按中性处理。原实现保留，便于恢复。
- 当前台架流程：真实 GO → 仅通过 0x210 请求 5% 微驱动 5 s（可配 0~5%，0 为中性）→ 50% 制动 10 s → 中性/FINISH；保留 0x301 心跳与超时、按路由限幅、转向归中保护。
- ZLG 模式缓存：默认读取 `/run/zlgcan_bridge/<can.device>.mode`。CAN 打开后的恢复阶段先处理实时帧；若已收到有效长度模式帧则禁止缓存覆盖，否则应用一次桥会话快照，随后只接收实时帧。模式串周期保活；不恢复任何 RES GO/急停事件。

### 7.3 `localization_manager` / `ndt_localization` / `kiss_icp_wrapper`

- 定位双模式：默认 `LOC_KISS_ICP`（CG-410 + EKF，可选 KISS 速度）；满足 RACE + `prefer_ndt_in_race` + `/ndt/map_ready` 时切 `LOC_NDT`。
- `localization_manager` 发布 `/localization/pose`、`/system/localization_ready`、`/system/localization_confidence`、`/system/localization_mode`、`/system/lap_count`（Transient Local）。
- `kiss_icp_wrapper` 参数：`deskew=true`、`max_range=50.0`、`min_range=1.5`、`voxel_size=0.5`。
- `map_saver_node`：订阅 `/hesai/pandar`、`/kiss/odometry`、`/system/mission_state`，发布 `/ndt/map_ready`；`map_save_path=/tmp/wuta_lidar_map.pcd`、`voxel_size=0.2`、`accumulate_dist=0.5`。
- `ndt_localization_node`：订阅 `/hesai/pandar`、`/initialpose`、`/system/mission_state`，发布 `/ndt/pose`、`/ndt/path`、`/ndt/aligned_cloud`。

### 7.4 `cone_map_builder` 关键参数

`merge_distance=0.5`、`consolidation_distance=1.0`、`min_hit_count=3`、`localization_jump_threshold=1.0`、`localization_jump_max_speed=15.0`、`localization_jump_cooldown_sec=2.0`、`loop_closure_distance=3.0`、`mapping_laps=1`、`min_red_cones=12`、`min_blue_cones=12`、`min_map_average_confidence=0.40`、`min_map_color_balance=0.35`、`assign_colors=true`、`map_save_path=/tmp/wuta_cone_map.yaml`。闭合时按 `closure_low_support_*` 清理弱支持轨迹。以上参数用于真实感知模式；当前默认仿真走 `use_track_truth_map:=true`，不启动本节点。

### 7.5 `lidar_detection`

`detector_type` 可选 `traditional`（默认）或 `dl`；常用参数 `use_ransac=true`、`cluster_tolerance=0.4`、`max_cone_width=0.5`、`max_detection_range=20.0`。接入 DL 后端需实现 `DLDetector()` 加载模型与 `detect()` 推理后处理，并在配置中设置 `detector_type: "dl"` 与 `model_path`。

### 7.6 `camera_detection` / `detection_fusion`

- 硬件默认加载 `yolov8sp2-int8.engine`（YOLOv8s-P2，输入 `[1,3,768,1280]`，INT8 校准）；类别 `0=red, 1=yellow, 2=blue`，1280x720 图像按比例缩放并上下补边。
- `detector_backend:=auto` 仅对 LW-DETR `.engine` 选择 C++ `lwdetr_tensorrt_node`，YOLO 模型走 Python 节点。
- 融合默认 C++ `detection_fusion_node_cpp`；`fusion_backend:=python` 可切回 Python 实现。
- 接口：相机检测 `/camera/yolo/cones`、`/camera/left/depth_registered`、`/camera/left/camera_info`；融合输出 `/perception/fused/cones`、`/perception/fusion/status`，橙锥调试 `/perception/debug/orange_*`。

### 7.7 感知调参与实测

- 旧的 `perception/config/field_tuning.yaml` 已停用；统一修改各模块 `config/*.yaml`（`camera_detection/config`、`lidar_detection/config`、`detection_fusion/config`）。全车 launch 不再覆盖算法阈值。
- 实机外参保存为 `perception/calibration/camera_lidar.yaml`，格式参考同目录 `camera_lidar.example.yaml`。
- 历史实测（2026-09-25）：点云时间戳→话题到达 93.7 ms，话题到达→全局检测 29.9 ms，融合端到端约 133 ms；橙锥调试输出 9.9 Hz、114/119 帧检出。

### 7.8 `planning` / `path_generator`

- `boundary_detector` 以在线 `ConeMap` 蓝黄配对生成局部中心线；局部配对连续失败 `local_pairing_min_streak`（默认 3）个周期才启用几何兜底，颜色严重失衡时立即启用；仍失败才用 Delaunay，且输出点数需达到 `delaunay_min_waypoints`（默认 3）。
- 短兜底中心线在 `path_generator` 中按 `trackdrive.speed.degraded_velocity` 限速，并拒绝无车前目标点的反向路径，保持上一条有效路径。