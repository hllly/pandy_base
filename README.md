# PandyArm Fullstack（Pandy 合并版）

## 套件内容
- 基于网格的 URDF，支持通过 `backend:=pandy|canopen` 切换后端。
- **Pandy SocketCAN** 插件，可针对单关节或全局配置 `direction`、`zero_offset_deg`、`speed_limit_rpm`、`torque_limit_nm`。
- 兼容 Ruckig 的 MoveIt 配置与通用 Bringup，两个后端均可直接使用。
- 自带工具：`/e_stop` 安全管理器与 VCAN 位姿演示程序。

## 架构总览

整个工程围绕 ROS 2 生态划分为五个层次，整体数据流以 `/joint_states`、`torque_cmd` 为主干向上游传递：

1. **建模与硬件层**（`pandyarm_description`、`pandyarm_ee_canopen`、`pandy_hardware`、`pandy_interfaces`、`pandy_tools`）
   - 提供 PandyArm 的 URDF/Xacro、网格资源与两套硬件后端（Pandy SocketCAN、通用 CANopen）。
   - `pandy_hardware` 封装 HAL，负责从驱动板读取角度/速度/力矩并发布 `/joint_states`，同时监听 `torque_cmd` 等指令话题。
   - `pandy_interfaces` 定义所有自研消息/服务（如 `ImpedanceCmd`、`SystemOrder`），`pandy_tools` 提供调试脚本与 VCAN 演示。

2. **系统集成层**（`pandyarm_bringup`、`pandyarm_moveit_config`、`pandyarm_vision`、`rta_supervisor`）
   - Bringup/MoveIt 启动文件处理仿真与实机流程，支持后端切换、MoveIt-SRDF、Panda 风格的规划场景。
   - `pandyarm_vision`、`sensor_fusion_ukf_smoother`、`shape_sensing_closedloop` 等负责视觉/FBG/惯性数据融合，为控制器提供末端位姿与曲率估计。
   - `rta_supervisor`、`anomaly_bocpd_monitor` 提供安全监控、实时执行监督与异常检测。

3. **控制器族**（以 `*_controller` 结尾的包）
   - **经典/自适应**：`adaptive_mrac_controller`、`sliding_mode_controller`、`phri_impedance_controller` 等，用于快速验证不同控制律。
   - **优化/任务空间**：`tsid_controller`、`wbc_qp_controller`、`osc_controller`、`variable_compliance_controller`，将任务空间目标转为关节力矩。
   - **MPC/ILC**：`economic_mpc_controller`、`nmpc_cbf_controller`、`nmpc_tube_mpc_controller`、`ilc_repetitive_controller`、`sampling_mppi_controller`，覆盖 NMPC、Tube-MPC、MPPI 与学习型控制。
   - **专用控制**：`tendon_tension_allocator`、`spirgrip_controller`、`shape_sensing_closedloop` 等适配柔性或多腱执行器。
   - 所有控制器都订阅 `/joint_states`（可选融合后的状态）、目标话题（Pose/Trajectory），并输出 `torque_cmd` 或等效命令。

4. **规划与时间参数化**
   - `jerk_scurve_planner`、`time_opt_bangbang_planner`、`time_parameterizer` 负责单自由度/多自由度的离线或在线时间参数化。
   - `moveit_speed_scaling_planner`、`chomp_constrained_planner`、`online_velocity_scaler` 拓展 MoveIt 轨迹生成与在线速度缩放。

5. **学习与系统辨识**
   - `dyn_param_id`、`gp_residual_compensator`、`koopman_learner`、`sensor_fusion_ukf_smoother` 负责动力学辨识、残差学习、状态估计。
   - 这些包通常通过服务或话题输出估计参数（如惯量、残差力矩、Koopman 矩阵），供控制器在运行期更新模型。

> **数据流简述**：硬件层负责将实际关节状态发布到 `/joint_states`，各类估计模块可生成融合状态并回写；控制器订阅状态、任务目标与力传感器信息，计算后发布 `torque_cmd` 或速度命令；规划器与 MoveIt 产生的轨迹可直接发送到控制器或 `FollowJointTrajectory` 接口，最终经 `pandy_hardware`/`pandyarm_ee_canopen` 驱动执行。

依照上述分层，你可以在不影响其它模块的前提下替换、串联任意控制器或规划器。例如：将 `economic_mpc_controller` 输出的关节加速度传递给 `invdyn_pd_ruckig` 转为力矩，或在 `moveit_speed_scaling_planner` 前接入 `jerk_scurve_planner` 做速度整形，实现软硬件协同控制。

## 编译与运行（vcan + Pandy）
```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 up

cd pandyarm_fullstack_pandy_merged
colcon build --symlink-install
source install/setup.bash

# Bringup + MoveIt:
ros2 launch pandyarm_moveit_config hardware.launch.py backend:=pandy can_interface:=vcan0
# Send a tiny traj to j1:
ros2 run pandy_tools vcan_demo_position.py
# ESTOP:
ros2 topic pub /e_stop std_msgs/Bool 'data: true'
```

## 切换至 CANopen 后端（示例）
```bash
ros2 launch pandyarm_moveit_config hardware.launch.py backend:=canopen can_interface:=can0
```

## 单关节定制参数
在 `pandyarm_description/urdf/pandyarm_mesh_backend.urdf.xacro` 中，Pandy 后端默认引用
`global_*` 参数。若需要单独覆盖，可在宏调用处修改对应值。默认配置：
- `direction=+1`（若机械装配方向相反，可改为 `-1`）
- `zero_offset_deg=0`（上机后写入标定零位）
- `speed_limit_rpm=600`、`torque_limit_nm=10`（可按电机额定能力调整）


## 高级控制节点（可快速定制）
- YAML：`pandyarm_bringup/config/pandy_protocol_map.yaml` 可随时对齐固件字节布局，支持多帧、字段类型、偏移与缩放。
- 节点：
  - `pandy_advanced/impedance_node.py` 订阅 `pandy/impedance_cmd`（ImpedanceCmd），依据 YAML 打包后通过 RawCommand 下发。
  - `pandy_advanced/hybrid_node.py` 订阅 `pandy/hybrid_cmd`（HybridCmd），流程相同。
  - `pandy_advanced/fault_manager.py` 轮询 `faults.params` 列表并发布 `pandy/fault_state` 与 `/diagnostics`，提供 `pandy/reset_fault` 服务。

### 示例流程
```bash
# 启动（含高级控制节点）
ros2 launch pandyarm_bringup hardware_can0_1khz.launch.py

# 阻抗
ros2 topic pub /pandy/impedance_cmd pandy_interfaces/ImpedanceCmd '{"angle_rad":[0.0,0,0,0,0,0],"kp":[10,10,10,10,10,10],"kd":[0.5,0.5,0.5,0.5,0.5,0.5],"tff":[0,0,0,0,0,0],"mode":0}'

# 力位混合
ros2 topic pub /pandy/hybrid_cmd pandy_interfaces/HybridCmd '{"position_rad":[0.1,0,0,0,0,0],"torque_nm":[1.2,0,0,0,0,0],"mode_flag":[1,0,0,0,0,0]}'

# 清故障
ros2 service call /pandy/reset_fault pandy_interfaces/srv/ResetFault "{all_joints: true}"
```


## 常用默认值（可在 YAML/参数中覆盖）
- 命令 ID：system=0x08、pos=0x0B、vel=0x13、tor=0x14、impedance=0x17、hybrid=0x18、get_state=0x24。
- 寄存器地址：angle=38001、speed=38002、torque=38003、fault=40001、warn=40002、status=41001、mode=41002、enable=41003、heartbeat=42001、errcount=42002。
- 状态字位沿用 CiA402 常见定义（bit0..bit7）。
- `EnableManager`：自动检测未使能/急停/故障状态，通过 `orders` 指令实现上电自动使能与急停释放。
