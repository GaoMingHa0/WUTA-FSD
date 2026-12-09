# 当前默认：五维 LTV-MPC

正常驾驶默认启用 MPC；`mpc.enabled: false` 可切回下文的 Pure Pursuit + PID。
车检、制动台架、任务使能与急停入口保留原流程。MPC 失败不回放旧驱动请求。

## 状态、模型和代价

- 外部状态/参考顺序固定为 `[X, Y, psi, vy, vx]`，无角速度状态。
- X/Y 位于 map，psi 为车体航向，vx/vy 为车体 X 前/Y 左速度，单位 m、s、rad。
- **路径、定位和速度必须约定同一个质心参考点。** 本实现不自动补偿 INS 安装杆臂。
- 内部独立状态是 `[X,Y,psi,vx]`，控制是 `[delta,ax]`；横向速度为代数输出：
  `vy = lr/L * vx * tan(delta)`，航向更新 `psi += dt * vx/L * tan(delta)`。
  位置按车体纵横向速度旋转到 map 后积分；`vx += dt * ax`。
- 实测 vy 减去上周期转角对应的模型 vy，作为本预测窗口内的常值横向扰动，
  按 `mpc.max_lateral_correction` 限幅，影响位置预测和 vy 输出。它不是侧滑动力学。
- 沿每步参考线性化得到仿射 LTV 模型，保留常数项；代价恰好三项：
  `sum ||x-x_ref||_Q² + sum ||u-u_ref||_R² + sum ||u-u_previous||_S²`。
  最后一个状态的 vy 使用最后一个控制区间的转角，没有虚构终端控制。
- 线性模型消元后，用 Eigen LDLT + ADMM 求解带线性约束的凸 QP。
  不再需要 CppAD/IPOPT。约束包括转角、转角速率、加减速度、加速度变化率和纵向速度。
  首个控制变化率使用实际控制周期，其余使用预测 dt。

## 从已有路径生成参考

`/planning/final_waypoints` 仍使用原有 Lane 消息。控制侧直接读取位置和目标速度，
不需要规划器输出转角，不做全局 `y=f(x)` 拟合。

1. 去除连续重复点，以折线弧长参数化；几何切线航向展开，计算带正负号的局部曲率。
2. 局部路径首点在车前时，允许沿首段切线有限向后延伸，令时间零参考对应车辆投影，避免追赶移动首点导致多余加速。
   在前次进度附近投影匹配，并限制航向与向前搜索窗口，避免八字/重复圈跳分支。
   同一几何的速度更新保留进度；几何变化的在线局部路径重新匹配。重置后首次匹配优先首个等距分支。
3. 规划速度做空间加减速可行性处理，按预测时间步生成参考；零速时仍允许向正速度目标起步。
4. 质心路径参考满足 `beta=asin(lr*kappa)`，`psi_ref=chi-beta`，
   `vx_ref=V*cos(beta)`，`vy_ref=V*sin(beta)`，
   `delta_ref=atan(L*kappa/sqrt(1-(lr*kappa)^2))`；参考 ax 为纵向参考速度差分。
5. 停车赛项末点速度为零，末端保持；Trackdrive 的局部路径末端不能当作停车终点，
   局部路径不足最大预测窗口时，使用已知的完整预测区间，至少保留 `mpc.prediction.min_horizon` 步；
   不向未知前方外推，也不把局部可见范围末端当成停车目标。只检查当前预测前缀的曲率及区间内顶点，
   远处曲率异常不再拒绝整条路径；当前位置曲率超限、前缀短于最小步数时仍拒绝并停车。
   当前使用折线位置、展开航向与平滑曲率插值，稀疏路径转角突变仍需由规划侧改善几何连续性。

无效参考或 QP 不收敛/超时时请求制动，零速度、零转角，按当前赛项制动开度上限执行。
失败日志区分路径点不足、匹配失败、最小预览不足、曲率超限和 QP 不收敛；
成功日志 `horizon=实际区间数/最大区间数` 可观察预测前缀是否缩短。
定位、速度和路径检查数据时间戳及有效期；这些输入缺失时沿原停车入口处理，
速度反馈过期时原入口只发布零纵向开度，不代表主动制动。

## 执行层与参数

参数位于 `config/controller.yaml` 的 `mpc` 分组，轴距、转角和转角速率沿用现有
`vehicle` / `control` 参数。`rear_length: 0.807` 是轴距一半的初始化值，**需要实测质心位置**。
速度默认按车体坐标解释；源数据若已在 map 中，设置 `mpc.velocity_in_map_frame: true`。

MPC 转角直接转换为 Command 的度数，不再经过 Pure Pursuit 或额外转向/速度平滑。
ax 按控制周期累计成纵向速度请求，并以 `mpc.actuation.speed_error_limit` 限制相对实测速度的偏差；
再换算为速度大小，由现有各赛项速度 PID 转为驱动/制动开度。首拍 PID 只初始化时间。
这里累计的是**请求加速度**，还没有执行器标定的加速度闭环，模型预测不等于实车实际加速度。
控制变化代价中的上一项也使用上次下发转角和请求加速度。

建议以 Release 编译。`mpc.solver.max_solve_time` 必须小于控制周期；实时预算仍需目标工控机验证。

验证：`test_mpc` 覆盖模型、零速起步、左右曲率、QP 修正方向/约束、速度更新、末端保持、
局部路径不足、重复圈、无效输入及默认求解预算下 200 周期圆弯闭环；
`test_speed_pid` 验证原纵向执行层。
手工 ROS 集成测试（独立 DDS domain 217，模拟执行器）：

```bash
python3 src/control/controller/test/ros_mpc_smoke.py \
  install/controller/lib/controller/controller_node \
  src/control/controller/config/controller.yaml
```

在已 source ROS 与工作区环境的 `ros2_ws` 目录运行，覆盖直线偏差闭环和路径超时。


## 迁移到最新版 WUTA

本目录为独立的 `/home/czh/WUTA-MPC` 工作副本，原 `/home/czh/WUTA` 未作修改。
基线为 WUTA `d5b8ac0`、WUTA-FSD `33eb31c`，子模块固定到主仓库记录的提交。
从原工作副本迁入 `MPC.hpp`、`MPC.cpp`、算法测试和 MPC 节点接线；
保留新版控制节点的急停锁存、任务流程、Pure Pursuit 和各赛项参数。
未复制旧版启动文件、旧惯导适配器或旧规划器修改。

新版 `/planning/final_waypoints` 的 Lane 和 `/localization/pose` 均为 map，
`ins_simulator` 的 `/chcnav/velocity` 为 base_link 速度，默认配置可直接接入。
`Command.angle` 仍为前轮角度（度），`throttle_brake` 仍是带符号的开度，
由新版 CAN 链路或仿真执行器消费。旧仿真配置格式与新版 modules 格式不同，
仿真参数应修改新项目根目录的 `config/simulator_defaults.yaml`。

构建和验证（从新的工作区运行）：

```bash
cd /home/czh/WUTA-MPC/WUTA-FSD/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to controller --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select controller
colcon test-result --verbose
python3 src/control/controller/test/ros_mpc_smoke.py \
  install/controller/lib/controller/controller_node \
  src/control/controller/config/controller.yaml
python3 src/control/controller/test/ros_mpc_sim_smoke.py
```

`ros_mpc_sim_smoke.py` 在独立 DDS domain 218 中加载本副本的真实车辆模型和
新版 INS 模拟器，把控制输出直接接到仿真执行器，使用真值提供 map 位姿，
检查起步、直线偏差收敛和惯导速度消息。它不经过 CAN、EKF、感知或规划器；
完整赛道启动仍使用根目录 `./start_simulator.sh`，需要另行构建完整 FSD 和仿真包。

当前验证不代表实车验证或完整赛道性能验证。新版车辆模型固定输出 vy=0，
高速侧偏反馈的真实性仍受该上游实现限制；本次没有替换车辆动力学。


## GUI 选择控制算法

从 `/home/czh/WUTA-MPC` 运行 `python3 -m wuta_gui`，在“启动仿真”页的
“控制算法”中选择“ MPC（模型预测控制）”或“Pure Pursuit + PID”。默认 MPC。
选择随本次启动生效，不改写 controller.yaml；仿真运行期间不可切换，停止后可重新选择。
命令行同样支持 `./start_simulator.sh controller_algorithm:=pure_pursuit` 或
`controller_algorithm:=mpc`。修改 launch 文件后需重新构建 simulator_bringup。
