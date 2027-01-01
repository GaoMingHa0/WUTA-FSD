# WUTA-FSD

武汉理工大学无人驾驶方程式赛车自动驾驶算法栈。
由BITFSD https://github.com/bitfsd/fsd_algorithm.git 二次开发而来。

---

## 硬件平台

| 设备 | 型号 |
|------|------|
| 工控机 | NUVO-7160GC（配置待定） |
| 激光雷达 | RS-LiDAR-M1 |
| 组合导航 | 华测 CG-410（GNSS + IMU） |
| 相机 | 待定（接口已预留） |

---

## 系统架构

```
传感器层
  RS-LiDAR-M1 ──→ lidar_detection  ──→ ConeArray
  相机(预留) ──→ camera_detection ──→ ConeArray  ──→ detection_fusion
  华测CG-410 ──→ /chcnav/odometry, /chcnav/velocity ──→ 定位 / 控制

定位层（双模式）
  EXPLORE: KISS-ICP + EKF(CG-410) ──┐
  RACE:    NDT 地图匹配            ──┴──→ /localization/pose

建图层
  ConeArray + pose ──→ cone_map_builder ──→ ConeMap（loop closure检测）

规划层
  ConeMap ──→ boundary_detector(局部路径/冻结全局中心线) ──→ path_generator ──→ Lane
  三模式：trackdrive / skidpad / acceleration

控制层
  Lane + pose ──→ controller(MPC) ──→ Command → VCU

系统管理
  mission_manager：唯一状态机发布者，IDLE→READY→EXPLORE→…→FINISH
```

Trackdrive 完赛圈数只在 `mission_manager.yaml` 配置，由 `MissionState.trackdrive_finish_laps` 下发。正式圈数达标后，`path_generator` 固定过线投影，沿中心线生成 25 m 零速末端停车路径。控制器停稳后复用 `/system/mission_complete` 上报，任务机复核圈数后才从 `RACE` 转到 `FINISH`。

---

## 目录结构

```
WUTA-FSD/
├── docs/
│   └── FSD系统-模块详解与通信链路.md   # 各模块职责、接口、通信与运维要点的唯一维护入口
├── REFACTOR.md              # 详细重构计划和进度
├── ros2_ws/
│   └── src/
│       ├── common/
│       │   ├── wuta_msgs/           # 自定义消息定义
│       │   └── wuta_tools/          # 工具库
│       ├── perception/
│       │   ├── lidar_detection/     # LiDAR锥桶检测（PCL/DL双后端）
│       │   ├── camera_detection/    # 相机检测（预留）
│       │   └── detection_fusion/    # 多源融合（预留）
│       ├── localization/
│       │   ├── kiss-icp/            # [submodule] KISS-ICP
│       │   ├── robot_localization/  # [submodule] EKF/UKF融合
│       │   ├── kiss_icp_wrapper/    # RS-LiDAR-M1 参数 + KISS里程计净化器（INS交叉校验）
│       │   ├── localization_manager/# 双模式切换，统一输出/localization/pose
│       │   └── ndt_localization/    # NDT地图匹配 + 地图保存
│       ├── mapping/
│       │   └── cone_map_builder/    # 锥桶地图构建，loop closure检测
│       ├── planning/
│       │   ├── boundary_detector/   # Delaunay三角剖分中心线提取
│       │   └── path_generator/      # 三模式路径生成
│       ├── control/
│       │   └── controller/          # LTV-MPC横向 + PID纵向控制
│       └── system/
│           ├── can_interface/       # CAN 链路节点（0x210 保活发送 / 0x301 上线心跳 / 0x501 状态解析，SocketCAN）
│           └── mission_manager/     # 任务状态机
└── ros/                     # 原ROS1代码（见master分支）
```
