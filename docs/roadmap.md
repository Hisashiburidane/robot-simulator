# ROS 仿真器工程路线图

目标是提供一个无需活动场地的 ROS 学习工作台。学习顺序为命令与接口、设备操作与反馈、任务场景、算法实验。PuppyPi 是首个设备配置。近期优先完善 L6 的 ROS 2 学习流程，让用户能发现节点和接口、手写命令、观察设备反馈，并通过原生 Humble CLI 验证结果。L0–L5 记录已有工程能力及后续工作。真机校准和 Rust 后端暂缓。

## 维护方式

- 本页是任务状态的唯一清单。每项使用固定编号，勾选表示约定的功能已经实现。未勾选项在链接的代码入口内有同编号的 `TODO(Ln-nn)`。一项任务可以涉及多个文件，主入口保留唯一一个编号标记。
- 按编号实现任务时，在同一次变更中更新代码和本页。达到验收条件后，删除对应 TODO、勾选任务，并注明验证命令或可复现实验。新增任务时，同时登记编号、入口和验收条件。
- 运行 `uv run --no-sync python scripts/check_roadmap.py` 检查编号、代码链接和 TODO 是否对应。

L0–L5 按原编号跟踪。L6 的产品验收覆盖常驻原生 ROS 2 图、教学命令、设备回读和入门课程。

| 层级 | 建设重点 | 验收条件 |
| --- | --- | --- |
| L0 工程框架 | 仿真运行时、ROS 图、WebSocket 与前端入口分层 | 同一仿真运行时可直接步进，也可由 WebSocket 驱动。现有测试和前端构建通过。 |
| L1 ROS 开发基线 | 时钟、坐标、状态生命周期、核心传感器和消息契约 | 一个外部客户端能发速度命令、看到机器人运动、收到同一时刻的扫描与 TF，并验证停车和重置。 |
| L2 算法实验 | 固定场景、重复路线、故障注入、记录回放和指标 | 同一输入可重跑，可对比里程计、定位与地图在单一干扰下的变化。 |
| L3 原生 ROS 2 集成 | DDS 接入、QoS、标准消息、SLAM Toolbox、AMCL 和 Nav2 | 在选定的 ROS 2 发行版里，用真实节点完成回环建图和一次有反馈、可取消的导航。 |
| L4 机器人模型与硬件 | PuppyPi 实机规格、四足与地面接触、真实传感器模型、机械臂及附件 | 在同一套输入下，对比仿真和 PuppyPi 实测，记录偏差和适用范围。 |
| L5 工程验证与交付 | 多机、性能、自动化回归、软件或硬件在环、Python/Rust 一致性 | 固定场景在 CI 中运行，结果可追溯，替换后端后可复用同一套外部契约测试。 |

## L6 ROS 学习工作台

学习模式通过 `docker compose up --build learning-web` 启动。职责、接口和逐项验收见 [学习工作台说明](learning-workbench.md)。学习容器测试使用 Vite 代理连接真实 Humble CLI 和浏览器读取的仿真状态，结果写入 `runs/learning-validation/`。

- [x] **L6-01** 启动常驻 Humble 学习环境，网页、外部 ROS CLI 与适配器操作同一台虚拟机器人。 [代码入口](../examples/ros2_adapter.py)
- [x] **L6-02** 定义首个机器人设备配置，提供带命名空间的设备与场景目录。 [代码入口](../sim/learning.py)
- [x] **L6-03** 打通温湿度输入、ROS 传感器消息、灯光控制与真实设备状态回读。 [代码入口](../sim/puppy.py)
- [x] **L6-04** 实现学习命令会话，支持有限的真实 ROS 2 CLI 命令、流式输出、中断和断线清理。 [代码入口](../sim/learning_terminal.py)
- [x] **L6-05** 将发现接口、读传感器、控制设备和命令历史组成首页学习流程。 [代码入口](../src/LearningLab.tsx)
- [x] **L6-06** 复用设备目录和命令执行器接入巡线、雷达、相机与识别实验，并验证跨页共享状态。 [代码入口](../src/learning.ts)
- [x] **L6-07** 接入机甲舱门和镭射灯效课程。通过 ROS 2 服务控制舱门、用话题触发光效，并把仿真状态传给 3D 特写和设备回读。 [代码入口](../sim/learning.py)
  验证由 `learning-test` 覆盖舱门打开、闭合、开度读回与灯效自动熄灭。虚拟 ROS 回归覆盖暂停和重置。 [课程序列及接口](learning-workbench.md#首个设备配置和学习场景)
- [x] **L6-08** 验收机甲挂架、Super Pack 的过热恢复和 Fold Booster 的取消重试。 [代码入口](../examples/learning_smoke_test.py)
  Humble 容器通过过热恢复、暂停时取消折跃、状态回到待机以及再次完成。虚拟 ROS 回归覆盖暂停时的 rosbridge 节流。 [两项实验](learning-workbench.md#机甲附件实验) · [设备实现](../sim/mech.py)
- [x] **L6-09** 验收 Tornado Pack 的吊舱独立控制、同步控制、关节反馈和 TF。 [代码入口](../examples/learning_smoke_test.py)
  Humble 容器通过独立与同步控制、关节读回、带命名空间的 TF 及回中位拆卸。 [实验与命令](learning-workbench.md#tornado-pack-吊舱控制)
- [x] **L6-10** 验收 Armored 舱盖排障、Fold Speakers 声道控制、RVF‑25 扫描周期和 TF。 [代码入口](../examples/learning_smoke_test.py)
  Humble 容器通过舱盖卡滞诊断与恢复、左右声道电平与静音、RVF 扫描周期字段和 TF。虚拟 ROS 回归核对扫描间隔和时间戳。 [仿真设备](../sim/mech_devices.py) · [实验与命令](learning-workbench.md#armored-pack-舱盖排障)

## L0 工程框架

- [x] **L0-01** 提取 `sim/runtime.py`。在一处维护物理步进、PuppyPi 更新、采样顺序和静态传感器坐标。 [代码入口](../sim/runtime.py)
- [x] **L0-02** 分开运行入口。 `sim/server.py` 负责实时节拍和 WebSocket，`sim/protocol.py` 负责虚拟 ROS 图和消息，`sim/__main__.py` 解析启动参数。 [代码入口](../sim/server.py)
- [x] **L0-03** 提供可直接用于 CI 的基线入口。固定步数模式使用从零起算的整数纳秒时间，默认从仓库初始状态开始并输出 JSON。 [代码入口](../sim/__main__.py)

```sh
uv run python -m sim --steps 100
```

实时模式仍通过 `pnpm dev` 或 `uv run python -m sim` 启动。当前依赖关系是 Three.js 工作台和客户端通过 rosbridge 连接 ROS 图，ROS 图驱动仿真运行时，运行时调用场景、设备和算法实现。实时模式和固定步数报告都使用仿真时间戳。

## L1 ROS 开发基线

- [x] **L1-01** 统一仿真时间、系统时间和单调时间的职责。实现运行、暂停、继续、单步、重置、倍率和重置时的时钟跳变处理。 [ROS 2 Clock and Time](https://design.ros2.org/articles/clock_and_time.html) · [Simulation Interfaces](https://github.com/ros-simulation/simulation_interfaces) [代码入口](../sim/runtime.py)
- [x] **L1-02** 定义 v1 场景文档和实体接口。可保存与加载仓库、走廊和训练场、起始位姿、种子、传感器参数及道具；可查询、生成、移动和删除道具/障碍物。每步按设备控制、底盘运动与碰撞、传感器采样的顺序执行。 [代码入口](../sim/scenario.py)
- [x] **L1-03** 核对国际单位制、相机光学坐标、坐标变换及发布权。建立 `map → odom → base_link → sensor` 树，并单独记录仿真真值。冻结 TF、 odom、scan、IMU 和 joint states 的最低契约。 [REP 103](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst) · [REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst) [代码入口](../sim/runtime.py)

  默认由内置定位器发布 `map → odom`，底盘里程计发布 `odom → base_link`，传感器外参由 `/tf_static` 发布。真值单独使用 `world` 帧。激光、IMU、超声波和相机光学帧的外参集中维护在 `sim/engine.py`。平面仿真包含 x/y/yaw，传感器安装尺寸为近似值。L3-03 的 SLAM Toolbox 容器用例已验证带命名空间的动态和静态 TF，并确认外部节点发布 `map → odom`。
- [x] **L1-04** 确定命令优先级、超时和断开时的行为。统一速度、位姿、步态、动作与手动控制的切换。为重复请求、导航抢占、服务超时和错误状态确定可测试的结果。 [代码入口](../sim/protocol.py)

  验证：容器测试 `docker compose run --build --rm test`。覆盖入口与抢占、超时、重复目标 ID、非法终态、断开和导航取消的断言位于 `tests/test_virtual_ros.py`。
- [x] **L1-05** 将 ROS 消息字段、单位、发布频率和帧名变成契约测试。覆盖自定义话题、服务、动作、参数、节点发现、消息大小、慢客户端和断线重连。 [rosbridge 协议](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md) [代码入口](../tests/test_wire.py)

  验证：`docker compose run --build --rm test` 同时执行进程内接口测试和连接容器内模拟器的 WebSocket 契约测试。坐标/时间戳、节点图、1 MiB 自定义消息、4 MiB 上限、重连和发送队列容量分别由 `tests/test_wire.py` 与 `tests/test_virtual_ros.py` 覆盖。

## L2 算法实验

- [x] **L2-01** 定义可运行的实验文件。包含场景、起始位姿、种子、传感器配置和按仿真步发送的控制序列。先用仓库闭合路线和长走廊直行做基准。 [代码入口](../sim/experiments.py)
- [x] **L2-02** 明确传感器配置及故障注入。覆盖激光量程、分辨率、遮挡、噪声与丢点，里程计尺度误差和漂移，IMU 偏置，相机帧率、时间戳和标定，以及观测延迟和断流。 [代码入口](../sim/experiments.py)
- [x] **L2-03** 录制、回放和对比控制、真值、TF、传感器与算法输出。保存可重复输入与实验元数据。原生 ROS 模式使用 rosbag2，并分别检查录回放数据和控制闭环。 [rosbag2](https://github.com/ros2/rosbag2) [代码入口](../sim/experiments.py)
- [x] **L2-04** 设置可计算的指标和清晰的基准。含终点偏差、对齐坐标后的轨迹误差、回环前后变化、地图误差、规划到点成功率、碰撞次数、延迟及实时因子。 [代码入口](../sim/experiments.py)
- [x] **L2-05** 建立课程实验集。覆盖颜色和标签识别与跟踪、巡线、台阶、球类互动、触摸、超声波、雷达跟随和抓放。每项标明合成数据、内置演示和外接算法的适用条件。 [Hiwonder PuppyPi 课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/23.ROS2_AI_Vision_and_Tracking_Course.html) [代码入口](../sim/experiments.py)

  验证：容器测试检查样例实验可载入、记录可往返读取、故障注入可重复且完整输入能逐消息重放。运行 `uv run python -m sim.experiments experiments/corridor-straight.json --output runs`。原生 rosbag2 的录包辅助脚本为 `examples/record_rosbag2.sh`。课程清单由 `course_catalog()` 提供，并标明合成视觉和简化物理的限制。

## L3 原生 ROS 2 集成

- [ ] **L3-01** 选定参考的 ROS 2 发行版和 PuppyPi 固件版本，建立启动文件、ROS 参数、话题重映射和独立命名空间。用真机的接口清单核对 `puppy_control_msgs`、话题、服务和动作。 [代码入口](../examples/ros2_adapter.py)
  已提供 ROS 2 Humble 启动入口、真机与模拟器清单采集及离线对比。报告保留原始名称和类型，并记录 `puppy_control_msgs` 版本与已知固件标签。工作台适配器和网页命令目录可共享接口重映射，支持命名空间内的相对名称和绝对名称。真机实测仍需设备导出的清单。 [重映射工作台](learning-workbench.md#重映射原生-ros-2-接口) · [采集脚本](../examples/puppypi_hardware_inventory.sh) · [对比工具](../examples/compare_ros_inventory.py)
- [x] **L3-02** 完成标准消息和 QoS 对接。同步 `/clock` 和 `use_sim_time`，处理扫描、相机、IMU 和里程计的发布策略，为静态 TF 和地图配置正确的历史与持久性。 [ROS 2 QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst) [代码入口](../examples/ros2_adapter.py)
  `ros2-test` 已在 ROS 2 Humble 和 Fast DDS 下通过。容器验证了仿真时钟、扫描、IMU、里程计、关节状态、原始及压缩图像、相机内参和晚加入订阅者接收静态 TF。汇总见 `runs/ros2-validation/report.json`，观测数据见 `runs/ros2-smoke.json`。 [容器用例](../validation/ros2.json)
- [x] **L3-03** 在 RViz 与原生 ROS 2 命令行验证数据、TF 和外部控制。分开验证建图、已有地图定位、Nav2 规划器、控制器、障碍膨胀和恢复行为。 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) · [Nav2](https://github.com/ros-navigation/navigation2) [代码入口](../scripts/rviz_integration.py)
  SLAM 基础和回环用例已通过。原生 `/cmd_vel` 使仿真里程计移动约 0.57 米，SLAM Toolbox 发布有效地图和 `map → odom`，地图与定位均回传到 WebSocket。回环对照中，只有开启回环的组出现连接起步与返程扫描的约束。各次运行的节点编号见 `runs/slam-loop/comparison.json`。 [SLAM 用例](../validation/ros2.json) · [回环对照](../validation/ros2-loop.json)

  Nav2 仓库与走廊恢复用例均在 Humble 容器中通过。仓库验证了 AMCL 初始定位、代价地图膨胀、规划、约 0.17 米到点误差、取消后停车和 `Wait` 行为。走廊用例检测到路障并触发一次恢复，清障后原目标以约 0.24 米误差到达。报告见 `runs/nav2-smoke.json` 和 `runs/nav2-recovery-smoke.json`。 [Nav2 仓库用例](../validation/nav2.json) · [Nav2 恢复用例](../validation/nav2-recovery.json)

  在 Humble 容器的 RViz2 窗口中查看了 SLAM 地图、激光和 TF，也查看了 Nav2 的保存地图、全局代价地图和规划路径。用 RViz 工具栏点选初始位姿和目标，AMCL 定位后，Nav2 完成同一目标。`rviz-test` 写出 `runs/rviz-validation/report.json`、`slam.png` 和 `nav2-plan.png`。 [RViz 容器验收](../README.md#rviz-容器验收)
- [x] **L3-04** 支持算法切换和地图导入导出。统一每条 TF 的发布权。内置扫描匹配、仿真真值、SLAM Toolbox 和 AMCL 各自具有明确的数据来源。 [代码入口](../sim/mapping.py)
  `/sim/mapping_source` 选择扫描匹配、真值、SLAM Toolbox 或 AMCL。外部算法或真值模式下，由选中来源发布 `map → odom`。`/sim/map_io` 以 ROS `OccupancyGrid` JSON 结构导入导出并验证尺寸、分辨率与原点。SLAM Toolbox 和 AMCL 已在 L3-03 的对应容器用例中验证。

## L4 机器人模型与硬件

- [x] **L4-01** 建立 PuppyPi 四足 URDF，包含关节限位、惯量、独立碰撞形状和传感器接口；接入物理引擎并提供坡面、台阶和接触状态。 [Hiwonder 仿真课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/22.ROS2_Simulation_Course.html) [代码入口](../sim/robot_model.py) · [URDF](../models/puppypi/puppypi.urdf)
  `docker compose run --build --rm physics-test` 已在 ARM64 上通过。PyBullet 3.2.7 DIRECT 模式验证了 8 关节目标与反馈、碰撞接触、雷达、IMU、超声波与 RGB 图像。射线测得四级台阶高度为 0.06、0.12、0.18 和 0.24 米，坡面两点高差约 0.37 米。测试报告与指标见 `runs/physics-validation/`。 [容器用例](../validation/physics.json)
- [ ] **L4-02** 把舵机和关节接口接到运动控制，用真机数据校准步态、延迟、转弯、打滑、承重和姿态限制。在需要时使用 `ros2_control` 的硬件接口。 [ros2_control 硬件组件](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_components_userdoc.html) [代码入口](../sim/robot_model.py)
  `FourLegRuntime` 已接通速度、关节目标和反馈。PyBullet 在平地用双关节逆运动学驱动对角步态。六个各 10 秒的回归工况覆盖站立、前进、后退、左右转向和行进中停车。站立最大漂移 0.23 毫米，指令 ±0.20 m/s 时前进和后退实测分别为 0.214 和 −0.219 m/s。停车后的最大位移为 2.3 厘米。指令 ±0.50 rad/s 时左右转实测为 0.261 和 −0.278 rad/s，转弯时机身离起点最远约 0.48 米。两关节腿仅支持纵向摆动。下一步用真机记录核对舵机响应和打滑，并校准负载及姿态限制。 [步态与地形测量](../examples/physics_validation.py)
- [x] **L4-03** 提升选装设备的保真度。完善机械臂和夹爪的工作空间、接触与抓取。完善雷达、相机、IMU、超声波与触摸的真实输出，处理遮挡、安装变化、传感器漂移和环境干扰。 [代码入口](../sim/robot_model.py)
  `SensorErrorProfile` 为雷达、IMU 和超声波提供可复现的噪声与偏置漂移，并支持雷达丢点、相机像素噪声和丢帧。`SensorMount` 驱动传感器采样并导出 ROS 静态 TF 消息，IMU 加速度包含安装偏移的影响，相机按场景几何渲染遮挡。`with_arm` 启用三关节机械臂、工作空间校验和双指接触后抓取。`with_bumper` 启用独立于足端接触的前置触摸传感器。模型尺寸、噪声和接触参数均为仿真近似值。

  ARM64 上复用既有物理镜像验证，13 项模型与传感器测试和固定步进指标均通过。默认模型左右转向的最大位移为 0.483 和 0.460 米，低于原有 0.60 米上限。运行 `docker compose -f compose.yaml -f compose.dev.yaml run --rm --no-deps --pull never physics-test`，报告写入 `runs/physics-validation/`。
- [ ] **L4-04** 补全真机迁移所需的附件与课程接口。包括动作文件、LED、点阵、蜂鸣器和语音模块，以及可选的视觉模型、手势识别和 ASR/TTS 适配。用支持的硬件和固件版本标注实测兼容性。 [代码入口](../sim/puppy.py)
  学习工作台已接入 RGB、16×8 点阵、定时蜂鸣、八路 PWM SQLite 动作组及外部视觉、手势和语音接口。相机参考节点从 RGB 帧计算检测框，ASR 识别文本和一次性 TTS 请求可接外部节点，也提供本机 whisper.cpp 与 macOS `say` 入口。新增内置足端坐标动作、可编辑的 `.feet.json` 和 SQLite 文件结构检查。动作回归使用生成的样例，厂商坐标模式导出文件、手势模型精度和真机固件兼容性仍待核对。 [足端坐标练习](learning-workbench.md#足端坐标练习) · [模型接入](learning-workbench.md#接入外部视觉和语音)

## L5 工程验证与交付

- [x] **L5-01** 加入多机实例、命名空间、共享场景与机器人之间的感知和碰撞。检查多客户端同时发命令与断线时的隔离。 [代码入口](../sim/fleet.py)
  实现记录：`FleetRuntime` 支持 2–16 个独立命名空间 ROS 图，统一场景时钟与静态地图，机器人碰撞盒参与底盘避碰和激光扫描；每机各自维护命令 owner、服务和连接，输出话题与 TF 帧自动加命名空间。逐 robot 同步步进，动态碰撞边界使用矩形近似。
- [x] **L5-02** 建立分层测试。包含纯仿真测试、WebSocket 线协议测试、真实 ROS 2 集成测试、场景回归以及可选的真机联调。保存输入、版本、随机种子、日志和结果。 [代码入口](../sim/validation.py)
  实现记录：`validation/container.json` 覆盖前端构建、Python/线协议套件和路线图；`validation/ros2.json` 运行真实 ROS 2 Humble + SLAM Toolbox 纯仿真联调。通用 manifest runner 保存命令、版本、种子、标准输出和结果；真机用例可按同一格式作为可选运行输入。
- [x] **L5-03** 建立运行指标与诊断。记录步进耗时、传感器帧率、丢包、队列和连接状态，用固定负载检查性能，提供可复现的安装和依赖版本。 [代码入口](../sim/diagnostics.py) · [负载脚本](../examples/load_simulator.py)
  实现记录：`/sim/diagnostics` 暴露最近 500 个 tick 的步进耗时、话题帧率、连接数、待发队列和累计丢帧。`uv run python examples/load_simulator.py --clients 8 --seconds 20 --output runs/load.json` 可重复施加多订阅端负载并保存报告；结果受运行主机影响，不作跨机器性能承诺。
- [ ] **L5-04** 以同一份场景、消息和实验契约验证候选 Rust 后端。对确定性数据做逐步对比，对随机传感器做统计对比。将差异记录为可复查的版本兼容信息。 [代码入口](../backends/rust/src/main.rs) · [Python 步进报告](../sim/__main__.py) · [对比接口](../sim/validation.py)

## 远期构想（未排期）

**基于 ROS 编程的联机游戏**。候选玩法是一分钟双人训练门挑战。玩家可以用按钮完成一局，也可以用 ROS 节点读取相机、识别信标和控制自己的机器人。后续立项时，先评估复用 L5-01 的多机命名空间与共享时钟，再考虑房间、计分、断线重连和赛后轨迹回放。当前迭代和验收以 ROS 功能为准。
