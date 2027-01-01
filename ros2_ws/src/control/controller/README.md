# 当前默认：五维 LTV-MPC

正常驾驶固定使用 MPC，不再提供其他控制算法或切换入口。
普通驾驶按下述闭环保护约定执行；车检不加路径或定位门槛，制动台架保留专用联锁与中位保护。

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
   远处曲率异常不再拒绝整条路径；当前位置曲率超限、前缀短于最小步数时仍拒绝该参考。
   当前使用折线位置、展开航向与平滑曲率插值，稀疏路径转角突变仍需由规划侧改善几何连续性。

Trackdrive 仅在正式 `/system/lap_count` 达到任务机下发的 `MissionState.trackdrive_finish_laps`，且收到末点零速的有效终端停车路径时，才按停车目标跟踪。仍在行驶时允许按参考补油，沿用原速度 PID。末点位置容差为 1.0 m，停稳速度阈值为 0.1 m/s；若在有效停车段内提前停稳，则保持停车，不再起步追末点，连续停稳 0.5 s 也可完成。两种情况均通过 `/system/mission_complete` 上报，任务机复核圈数后才进入 `FINISH`。

无效参考不得驱动。MPC 单次求解失败（包括 QP 不收敛或超时）时，纵向开度置中位，不回放旧油门；短时保持最近有效转角并按原角度限制限幅，无历史则归中。连续 0.5 s 无有效解上报控制故障，只有成功求解才重置该计时。
失败日志区分路径点不足、匹配失败、最小预览不足、曲率超限和 QP 不收敛；
成功日志 `horizon=实际区间数/最大区间数` 可观察预测前缀是否缩短。

## 普通驾驶运行保护

- `EXPLORE/MAPPING_DONE/RACE` 每个控制周期检查任务状态、位姿、速度和必需的最终路径。异常立即禁正驱动，默认从最后有效输入计 0.5 s 到期上报，不叠加宽限。首次进入普通驾驶最多等首条路径 `mpc.reference.path_timeout`（默认 0.5 s），等待时无驱动，空路径、无效路径和重放不续期。
- 带 Header 的动态输入按 ROS 时间检查采样年龄，拒绝非法、零、过期、重复、倒序或超前超过 50 ms 的戳，小幅超前按年龄 0。断流和持续故障独立用单调时钟检查，ROS 时间暂停也监控；任一超限即失效。时间跳变须重建进度和授权，急停及撤权不受时间过滤。
- Controller 和 CAN 接口各自检查任务状态、定位、速度、路径和控制指令的新鲜度；`/system/emergency` 为锁存急停通知，收到后停止普通控制输出，由 VCU 负责紧急制动。
- 本地确认故障时仅首次上报 `/system/emergency`（reliable、transient_local、深度 1），不转发收到的事件。无论本地故障、急停事件还是 `EMERGENCY` 状态，均锁存并清 PID/MPC 请求，绕过 PID 直接发布**一次**带当前戳、`speed=angle=throttle_brake=0` 的 `/control/command`，随后所有入口停发，本次运行不可自动恢复。
- 全零是中位，不是制动。CAN 接口独立清缓存，立即发 `0x301=0`，已开放控制发送时发一次中位离线 `0x210` 后停发控制帧，每 50 ms 继续发异常心跳。紧急制动由 VCU 执行，实车行为须另行核对；正常 PID 制动、赛项停车和 `FINISH` 完成信号不走急停分支。

## 执行层与参数

参数位于 `config/controller.yaml` 的 `mpc` 分组，轴距、转角和转角速率沿用现有
`vehicle` / `control` 参数。`rear_length: 0.807` 是轴距一半的初始化值，**需要实测质心位置**。
速度默认按车体坐标解释；源数据若已在 map 中，设置 `mpc.velocity_in_map_frame: true`。

MPC 转角直接转换为 Command 的度数，不再经过额外转向/速度平滑。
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
保留新版控制节点的急停锁存、任务流程和各赛项纵向执行参数。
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

真值位姿仅用于该独立测试，顶层仿真使用模拟 INS、EKF 与定位管理。该测试不代表实车验证或完整赛道性能验证。

## 控制模式

正常驾驶固定运行 MPC；GUI 和命令行不再提供控制算法选择，
控制器不再声明 `mpc.enabled` 参数。普通驾驶的授权及急停按上文运行保护执行。
纵向执行仍由速度 PID 将 MPC 的速度请求转为驱动或制动开度。
