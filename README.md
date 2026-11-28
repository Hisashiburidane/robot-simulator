# PuppyPi Lab

在 3D 场景里使用虚拟 PuppyPi，练习 ROS 话题、服务、动作、视觉、建图和导航。独立的 Python 进程模拟机器人及其传感器，并提供 rosbridge WebSocket 接口。网页、Python 脚本和其他 rosbridge 客户端可以同时连接。

开发顺序和验收条件见 [ROS 仿真器工程路线图](#ros-仿真器工程路线图)。

## 本地启动

需要 Node.js 22.12+、pnpm 和 uv。Python 3.10+ 及仿真依赖由 uv 管理。

```sh
pnpm install
pnpm dev
```

打开 [机器人实验台](http://127.0.0.1:5173)。默认 WebSocket 地址为 `ws://127.0.0.1:9090`。

只想先看效果时，可以在 `pnpm build` 后运行 `uv run python scripts/export_preview.py`，然后用浏览器打开 `dist/puppypi-preview.html`。这个文件自带 Python 仿真录制的仓库巡行数据，支持暂停、重播、调整视角和切换激光束。

- 在「机器人与设备」或「雷达与 SLAM」中，按住 **W / S** 前后移动、**A / D** 转向、**Q / E** 横移，按 **Space** 停止。也可以按住页面上的方向按钮。
- 先在仓库用理想参数驾驶，再切到有干扰，或单独增加里程计漂移。观察参考地图上的墙体重影，以及仿真真值与里程计轨迹的偏差。
- 长走廊的平行墙面提供了更难的定位条件。沿走廊轴向匀速移动时，连续的扫描往往相似。
- 「参考」地图用里程计投影扫描。「SLAM」默认显示内置扫描匹配产生的 `/map`。有外部算法发布地图时，界面会改用外部输出。
- 场景选择器旁可以切换机器人外观。内置可变战机支持人形、半变形和战机三种形态。RobotExpressive 和毅力号火星车在选中后从网上加载，界面会显示来源。所有外观共享 PuppyPi 的平面运动、碰撞和传感器。[Three.js RobotExpressive](https://github.com/mrdoob/three.js/tree/dev/examples/models/gltf/RobotExpressive) · [NASA 毅力号模型](https://science.nasa.gov/3d-resources/mars-2020-perseverance-rover/)

### 导入高精度机甲

在仿真视图选「导入 GLB」，选取含贴图的单文件 `.glb`。模型在浏览器里读取并自动缩放到场景尺寸。用「模型特写」查看细节，朝向不合适时用「转向 90°」。

- **Mecha Chimera Dyan** 约 60 万三角面。ChamberSu 发布，CC BY。[Sketchfab 下载页](https://sketchfab.com/3d-models/modural-robot-mecha-chimera-dyan-high-poly-mesh-becc5efade0048f2bcd6f9daf934ccd7)
- **High Poly Samurai Mech** 约 48 万三角面。Johnny Kaddissi 发布，CC BY。[Sketchfab 下载页](https://sketchfab.com/3d-models/high-poly-samurai-mech-43cfb1207bc046b89a106e740f2f826e)
- 如果下载包是 `.gltf` 加贴图，先解压并在 Blender 中导入 `.gltf`，再通过「文件 → 导出 → glTF 2.0」选择 `glTF Binary (.glb)`。共享 CC BY 模型时保留原作者、来源和许可证。[Blender GLB 导出说明](https://docs.blender.org/manual/en/latest/addons/import_export/scene_gltf2.html)

只跑后端时用 `uv run python -m sim`。只跑前端时用 `pnpm dev:web`，可用 `VITE_BRIDGE_URL` 指向另一个实现。后端支持 `--port`，默认绑定本机回环地址。用以下示例直接读雷达，练习发送控制时加上 `--drive`。

```sh
uv run python examples/scan.py
```

## 虚拟 ROS 实验

网页默认打开「ROS 工作台」。可以查看节点、选择话题订阅或发布消息，也可以用 JSON 调用服务和发送动作目标。先订阅 `/sim/state` 查看仿真状态，或者向 `/sim/run_action` 发送坐下目标，在下方 3D 视图里观察动作。顶部可以复制 WebSocket 地址，方便外部客户端接入。

切到「机器人与设备」可以手动驾驶、打开训练场，操作相机、机械臂和课程技能。切到「雷达与 SLAM」可以对比走廊与仓库的地图，调整传感器干扰，或在地图上选取导航目标。三个视图共享同一台仿真机器人。Python 后端可以单独启动，浏览器关闭后仍能处理接口。

```sh
uv run python examples/puppypi_ros.py graph
uv run python examples/puppypi_ros.py demo
uv run python examples/puppypi_ros.py camera frame.png
uv run python examples/puppypi_ros.py navigate 2.9 -2.0
```

### PuppyPi 课程对应功能

| 课程 | 仿真接口和行为 |
| --- | --- |
| 运动与姿态 | `/cmd_vel` 和 `/cmd_vel_nav` 接收标准 Twist。Hiwonder 的 `/puppy_control/pose`、`/puppy_control/gait` 和 `/puppy_control/velocity` 控制姿态、步态与速度。厂商 Velocity 的平移速度用 cm/s，旋转速度用 °/s。训练支持 trot、walk、amble、原地踏步、高低站姿和 `/joint_states`。用 `/sim/kinematics` 输入四组 `{x,z}` 足端坐标（m），求解模拟腿的两关节角。 [运动课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/20.ROS2_Motion_Control_Course.html) |
| 动作组与机械臂 | 调用 `/puppy_control/runActionGroup`，例如 `{"name":"sit.d6a","wait":true}`，或通过 `/sim/run_action` 接收进度并取消。`/sim/actions` 接受 `{"name":"trial","duration":1.2,"keyframes":[{"time":0,"pose":{"pitch":-0.2}},{"time":0.5,"pose":{"pitch":0.2}}]}`。机械臂通过 `/sim/arm` 接收基座坐标下的 `x,y,z`（m）和 `grip`（布尔值），支持目标块抓放。 [动作编辑课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/21.ROS2_PC_Software_Action_Editing_Course.html) · [机械臂课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/33.ROS2_Robot_Arm_Course.html) |
| 相机与视觉 | `/image_raw` 是 RGB8，`/image_raw/compressed` 是 PNG，`/camera_info` 带相机标定。消息的字节数组用 Base64 传输。训练场含颜色块、巡线胶带、AprilTag、台阶和供踢球练习的红球。`/sim/vision` 提供几何检测结果及标签位置，`/sim/vision/mask` 提供人形靶标前景掩膜。`/sim/color_threshold` 接收 `color` 和两组 0–255 的 `min/max` LAB 三元组。 [视觉课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/23.ROS2_AI_Vision_and_Tracking_Course.html) · [AprilTag tag36h11](https://github.com/AprilRobotics/apriltag/blob/master/tag36h11.c) |
| 雷达与底板传感器 | `/lidar_app/enter`、`/set_running` 和 `/exit` 控制雷达模式，`data: 1/2/3` 对应避障、跟随、警戒。完整服务名可从 ROS 消息台发现。订阅 `/ultrasonic`、`/touch` 读取超声波和触摸结果，`/sim/accessories` 可设置 LED 与点阵文字，`/ros_robot_controller/set_buzzer` 更新模拟蜂鸣器状态。 [传感器课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/29.ROS2_Sensor_Development_Course.html) · [雷达课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/30.ROS2_Lidar_Course.html) |
| 建图与导航 | 内置扫描匹配持续发布 `/map`、定位结果和 TF，`/sim/localizer` 可以切换到已知地图匹配。向 `/goal_pose` 发布 PoseStamped，或发送 `/navigate_to_pose`、`/navigate_through_poses` 动作目标。路径通过 `/plan` 发布，动作提供反馈、取消和结果。内置导航使用场景占据网格规划，用模拟位姿跟踪路径。 [建图课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/31.ROS2_SLAM_Mapping_Course.html) · [导航课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/32.ROS2_Autonomous_Navigation_Course.html) |
| 语音、手势与 AI | `/sim/voice` 和 `/sim/gesture` 注入识别结果，便于调试坐下、跳舞、巡线、警戒或抓取流程。订阅 `/sim/speech` 获取文本反馈，`/sim/temperature` 获取温度。`/sim/ai_scene` 返回靶标与场景数据。外部程序可以自己实现语音或视觉算法，再通过虚拟 ROS 控制机器人。 [MediaPipe 课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/27.ROS2_MediaPipe_Human_Robot_Interaction_Courses.html) · [语音课](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/28.ROS2_AI_Voice_Interaction_Courses.html) · [AI 课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/34.ROS2_AI_Large_Model_Courses.html) |

`/sim/capabilities` 返回当前技能、场景和动作。通过 `/sim/skills` 启动技能，例如 `{"mode":"color_track","color":"red"}`。通过 `/sim/fixtures` 移动或增加目标，例如 `{"id":"person1","kind":"person","color":"yellow","x":0.7,"y":-0.7,"size":0.6}`。使用 `kind:"obstacle"` 会同时影响碰撞、测距和导航。也可以传 `{"touch":true}` 或 `{"temperature":30.5}` 注入传感器数据。

组控实验可用 `uv run python -m sim --port 9091` 启动第二个实例，再执行 `uv run python examples/puppypi_ros.py --url ws://127.0.0.1:9090 --url ws://127.0.0.1:9091 group wave`。每个实例拥有自己的机器人和场景。

仿真主要覆盖接口和控制流程。运动是平面模型，台阶、步态和夹爪使用简化运动学；相机为合成图像，人脸与手势可用测试输入。厂商 APP、硬件 SDK、物理舵机与 WonderEcho 固件课程使用真机环境。厂商 `.d6a` 名称映射到虚拟动作；自定义动作使用 JSON 关键帧。真实 SLAM Toolbox、AMCL、Nav2 和云语音可由外部算法或 ROS 2 适配器接入。

## 接入原生 ROS 2

在能访问仿真 WebSocket 的 ROS 2 环境里运行下列命令。创建虚拟环境时用该 ROS 发行版支持的系统 Python。例如，Ubuntu 上的 ROS 2 Humble 使用 Ubuntu 22.04 的系统 Python。下面的适配器进程负责把 WebSocket 消息转成原生 ROS 2 消息。

```sh
source /opt/ros/humble/setup.bash
uv venv --python /usr/bin/python3 --system-site-packages .venv-ros
uv pip install --python .venv-ros/bin/python -r pyproject.toml
.venv-ros/bin/python examples/ros2_adapter.py
```

另开终端，加载相同的 ROS 2 环境后，检查话题并启动已安装的 SLAM Toolbox。

```sh
ros2 topic echo --once /scan
ros2 run tf2_ros tf2_echo odom laser
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true \
  slam_params_file:="$PWD/examples/slam_toolbox.yaml"
```

在浏览器驾驶机器人后，切到「SLAM」看地图，或者在 RViz 中将 Fixed Frame 设为 `map`，并把 RViz 的 `use_sim_time` 设为 `true`，添加 `/map` 和 `/scan`。适配器会转发仿真 `/clock`；算法节点和 RViz 必须设 `use_sim_time:=true`。适配器自身保留系统时间，以便持续读取 WebSocket 数据。适配器按 Sensor Data QoS 发布扫描和 IMU，并为 `/tf_static` 使用 Transient Local。加上 `--camera` 可桥接相机和标定。重置时钟会跳回零，重置实验后重新启动 SLAM Toolbox 可从空地图开始。

适配器默认接收 `/cmd_vel`。通过 `--cmd-topic /cmd_vel_nav` 可以练习 Hiwonder 示例里的控制话题。转到真机时，用 `ros2 topic list -t` 检查所用镜像的名称与类型，再做话题重映射。[PuppyPi 雷达课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/30.ROS2_Lidar_Course.html) · [PuppyPi SLAM 课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/31.ROS2_SLAM_Mapping_Course.html)

## ROS 仿真器工程路线图

目标是让同一个算法可以先在虚拟 PuppyPi 上开发，再接入原生 ROS 2 和真机。下面按依赖划分层级。每一级以可运行的测试或实验作为交付条件。当前框架为 L0，已有的姿态、感知、建图和导航可以作为后续各级的基准场景。

| 层级 | 建设重点 | 验收条件 |
| --- | --- | --- |
| L0 工程框架 | 仿真运行时、ROS 图、WebSocket 与前端入口分层 | 同一仿真运行时可直接步进，也可由 WebSocket 驱动。现有测试和前端构建通过。 |
| L1 ROS 开发基线 | 时钟、坐标、状态生命周期、核心传感器和消息契约 | 一个外部客户端能发速度命令、看到机器人运动、收到同一时刻的扫描与 TF，并验证停车和重置。 |
| L2 算法实验 | 固定场景、重复路线、故障注入、记录回放和指标 | 同一输入可重跑，可对比里程计、定位与地图在单一干扰下的变化。 |
| L3 原生 ROS 2 集成 | DDS 接入、QoS、标准消息、SLAM Toolbox、AMCL 和 Nav2 | 在选定的 ROS 2 发行版里，用真实节点完成回环建图和一次有反馈、可取消的导航。 |
| L4 机器人模型与硬件 | PuppyPi 实机规格、四足与地面接触、真实传感器模型、机械臂及附件 | 在同一套输入下，对比仿真和 PuppyPi 实测，记录偏差和适用范围。 |
| L5 工程验证与交付 | 多机、性能、自动化回归、软件或硬件在环、Python/Rust 一致性 | 固定场景在 CI 中运行，结果可追溯，替换后端后可复用同一套外部契约测试。 |

### L0 工程框架

- [x] 提取 `sim/runtime.py`。在一处维护物理步进、PuppyPi 更新、采样顺序和静态传感器坐标。
- [x] 分开运行入口。 `sim/server.py` 负责实时节拍和 WebSocket，`sim/protocol.py` 负责虚拟 ROS 图和消息，`sim/__main__.py` 解析启动参数。
- [x] 提供可直接用于 CI 的基线入口。固定步数模式使用从零起算的整数纳秒时间，默认从仓库初始状态开始并输出 JSON。

```sh
uv run python -m sim --steps 100
```

实时模式仍通过 `pnpm dev` 或 `uv run python -m sim` 启动。当前依赖关系是 Three.js 工作台和客户端通过 rosbridge 连接 ROS 图，ROS 图驱动仿真运行时，运行时调用场景、设备和算法实现。实时模式和固定步数报告都使用仿真时间戳。

### L1 ROS 开发基线（进行中）

- [x] 统一仿真时间、系统时间和单调时间的职责。实现运行、暂停、继续、单步、重置、倍率和重置时的时钟跳变处理。 [ROS 2 Clock and Time](https://design.ros2.org/articles/clock_and_time.html) · [Simulation Interfaces](https://github.com/ros-simulation/simulation_interfaces)
- [x] 定义 v1 场景文档和实体接口。可保存与加载仓库、走廊和训练场、起始位姿、种子、传感器参数及道具；可查询、生成、移动和删除道具/障碍物。每步按设备控制、底盘运动与碰撞、传感器采样的顺序执行。
- [ ] 核对国际单位制、相机光学坐标、坐标变换及发布权。建立 `map → odom → base_link → sensor` 树，并单独记录仿真真值。冻结 TF、 odom、scan、IMU 和 joint states 的最低契约。 [REP 103](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst) · [REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst)
- [ ] 确定命令优先级、超时和断开时的行为。统一速度、位姿、步态、动作与手动控制的切换。为重复请求、导航抢占、服务超时和错误状态确定可测试的结果。
- [ ] 将 ROS 消息字段、单位、发布频率和帧名变成契约测试。覆盖自定义话题、服务、动作、参数、节点发现、消息大小、慢客户端和断线重连。 [rosbridge 协议](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md)

### L2 算法实验

- [ ] 定义可运行的实验文件。包含场景、起始位姿、种子、传感器配置和按仿真步发送的控制序列。先用仓库闭合路线和长走廊直行做基准。
- [ ] 明确传感器配置及故障注入。覆盖激光量程、分辨率、遮挡、噪声与丢点，里程计尺度误差和漂移，IMU 偏置，相机帧率、时间戳和标定，以及观测延迟和断流。
- [ ] 录制、回放和对比控制、真值、TF、传感器与算法输出。保存可重复输入与实验元数据。原生 ROS 模式使用 rosbag2，并分别检查录回放数据和控制闭环。 [rosbag2](https://github.com/ros2/rosbag2)
- [ ] 设置可计算的指标和清晰的基准。含终点偏差、对齐坐标后的轨迹误差、回环前后变化、地图误差、规划到点成功率、碰撞次数、延迟及实时因子。
- [ ] 建立课程实验集。覆盖颜色和标签识别与跟踪、巡线、台阶、球类互动、触摸、超声波、雷达跟随和抓放。每项标明合成数据、内置演示和外接算法的适用条件。 [Hiwonder PuppyPi 课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/23.ROS2_AI_Vision_and_Tracking_Course.html)

### L3 原生 ROS 2 集成

- [ ] 选定参考的 ROS 2 发行版和 PuppyPi 固件版本，建立启动文件、ROS 参数、话题重映射和独立命名空间。用真机的接口清单核对 `puppy_control_msgs`、话题、服务和动作。
- [ ] 完成标准消息和 QoS 对接。同步 `/clock` 和 `use_sim_time`，处理扫描、相机、IMU 和里程计的发布策略，为静态 TF 和地图配置正确的历史与持久性。 [ROS 2 QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)
- [ ] 在 RViz 与原生 ROS 2 命令行验证数据、TF 和外部控制。分开验证建图、已有地图定位、Nav2 规划器、控制器、障碍膨胀和恢复行为。 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) · [Nav2](https://github.com/ros-navigation/navigation2)
- [ ] 支持算法切换和地图导入导出。统一每条 TF 的发布权。内置扫描匹配、仿真真值、SLAM Toolbox 和 AMCL 各自具有明确的数据来源。

### L4 机器人模型与硬件

- [ ] 用 PuppyPi 的尺寸、连杆、限位、质量、惯量和传感器外参建立 URDF/Xacro，区分用于显示的模型和碰撞形状。接入成熟物理引擎方案，用已有场景验证坡面、台阶和接触。 [Hiwonder 仿真课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/22.ROS2_Simulation_Course.html)
- [ ] 把舵机和关节接口接到运动控制，用真机数据校准步态、延迟、转弯、打滑、承重和姿态限制。在需要时使用 `ros2_control` 的硬件接口。 [ros2_control 硬件组件](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_components_userdoc.html)
- [ ] 提升选装设备的保真度。完善机械臂和夹爪的工作空间、接触与抓取。完善雷达、相机、IMU、超声波与触摸的真实输出，处理遮挡、安装变化、传感器漂移和环境干扰。
- [ ] 补全真机迁移所需的附件与课程接口。包括动作文件、LED、点阵、蜂鸣器和语音模块，以及可选的视觉模型、手势识别和 ASR/TTS 适配。用支持的硬件和固件版本标注实测兼容性。

### L5 工程验证与交付

- [ ] 加入多机实例、命名空间、共享场景与机器人之间的感知和碰撞。检查多客户端同时发命令与断线时的隔离。
- [ ] 建立分层测试。包含纯仿真测试、WebSocket 线协议测试、真实 ROS 2 集成测试、场景回归以及可选的真机联调。保存输入、版本、随机种子、日志和结果。
- [ ] 建立运行指标与诊断。记录步进耗时、传感器帧率、丢包、队列和连接状态，用固定负载检查性能，提供可复现的安装和依赖版本。
- [ ] 以同一份场景、消息和实验契约验证候选 Rust 后端。对确定性数据做逐步对比，对随机传感器做统计对比。将差异记录为可复查的版本兼容信息。

## Python 与 Rust 实现约定

Python 版在下列位置分层。Rust 版可以使用同一份场景和外部契约。

| 部分 | Python 版 | Rust 版计划 |
| --- | --- | --- |
| 场景与仿真 | `sim/world.json`、`sim/engine.py`、`sim/puppy.py`、`sim/runtime.py` | 读取相同的场景 JSON，按固定步长更新运动、碰撞和传感器。先比较理想参数下的轨迹和测距，再验证带噪声的结果分布。 |
| ROS 消息协议 | `sim/protocol.py` | 用 Serde 编解码同样的 JSON，保持话题、控制超时、参数和版本字段。 |
| 进程与网络 | `sim/__main__.py`、`sim/server.py`，基于 `asyncio` 和 `websockets` | 可用 Tokio 和 tokio-tungstenite，监听同一个地址。前端与 ROS 适配器直接切换地址。 |

### WebSocket v1

接受路径 `/` 和 `/rosbridge`。支持 rosbridge JSON 的发布订阅、服务请求及注册、动作目标和反馈结果。客户端可以声明自己的话题、服务和动作，其他客户端可以使用它们。虚拟 ROS 图和参数通过 `/rosapi/*` 查询。发布帧使用 `{"op":"publish","topic":"…","msg":{…}}`。订阅可按 ID 取消，`throttle_rate` 以毫秒计。原生 ROS 节点可以通过单独的 rclpy 适配器接入。[rosbridge 协议](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md)

| 话题 | ROS 2 类型 | 行为 |
| --- | --- | --- |
| `/cmd_vel`、`/cmd_vel_nav` | `geometry_msgs/msg/Twist` | `linear.x` 前进、`linear.y` 左移、`angular.z` 逆时针。两者是同一个模拟控制输入。最后一条命令有效，500 ms 无新指令或发送端断开后停止。 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 10 Hz、180 束、最大量程 5.5 m。丢失的束为 `null`，超量程为 `range_max`。ROS 适配器分别转为 NaN 和正无穷。 |
| `/odom`、`/imu/data` | `nav_msgs/msg/Odometry`、`sensor_msgs/msg/Imu` | 与扫描共用时间戳。位置用米，角度用弧度，旋转用四元数。 |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 动态 TF 为 `map → odom → base_link`，其中 `map → odom` 由内置扫描匹配器提供；关闭内置建图后只发布 `odom → base_link`。静态 TF 为 `base_link → laser / imu_link / ultrasonic_link / camera_optical_frame`，由仿真器发布，时间戳为零。 |
| `/sim/state` | 实验台 JSON | `protocol: 1`、实验编号 `run`、`layout`、`settings`、`truth`、`odom`、`velocity`、`collision`、`active`、`error`、`sim_time_ns`、`paused`、`rate`。 |
| `/sim/map` | `nav_msgs/msg/OccupancyGrid` | 用里程计和激光生成的参考栅格，坐标系为 `odom`。 |
| `/map`、`/sim/localization` | `nav_msgs/msg/OccupancyGrid`、`geometry_msgs/msg/PoseStamped` | 默认由内置扫描匹配产生。外部算法发布后接管输出，断开后恢复内置。 |

`/rosapi/topics` 和 `/rosapi/topic_type` 用于发现接口。`/sim/pause`、`/sim/resume` 控制运行状态，`/sim/step` 在暂停时推进一个 20 ms 固定步，`/sim/set_rate` 接收 `{"rate": 0.5}` 设置 0.1–4.0 倍速。顶部控制条也能调用这些服务。`/clock` 和其他 ROS 消息时间戳均使用仿真时间，起点为零；单调时钟只用于调度循环和服务超时，不向 ROS 消息提供时间戳。重置会让仿真时间回到零并发布新的 `/clock`，暂停状态和速度倍率保持不变。使用 ROS 客户端时，将节点的 `use_sim_time` 参数设为 `true`。

`/sim/configure` 接受可选的 `layout`（`warehouse`、`corridor` 或 `training`）、`preset`（`ideal` 或 `noisy`）、`noise`（0–0.25 m）、`dropout`（0–0.5）、`drift`（0–0.25）。`/sim/reset` 恢复场景的起始位姿和种子、停止运动并清空实验内的地图，保留场景、传感器参数和当前道具状态。切换场景时也会重置。

`/sim/scenario` 的 `action: "get"` 返回完整 v1 场景；`action: "load"` 接收 `scenario` 对象。场景包含布局、0–4294967295 的随机种子、以米和弧度表示的起始位姿、传感器噪声参数，以及最多 24 个带类型、颜色和位置的实体。加载前会验证整个文档，版本不符或字段无效时拒绝加载。`/sim/entities` 查询实体；`/sim/fixtures` 负责创建、移动和删除实体，例如 `{"id":"box1","kind":"obstacle","color":"red","x":1,"y":0,"size":0.4,"z":0}`，删除时使用 `{"id":"box1","remove":true}`。障碍物会同步加入激光遮挡和底盘碰撞模型。

```sh
uv run python -m unittest discover -s tests -v
PUPPYPI_BRIDGE_URL=ws://127.0.0.1:9090 uv run python -m unittest discover -s tests -p test_wire.py -v
pnpm build
```

第一条验证运动和消息处理。第二条连接独立启动的仿真进程，验证话题发现、静态 TF、扫描、转向和超时停车。Rust 版可原样运行第二条。

仿真器实现平面运动约束，3D 步态用于可视化。舵机、四足接触和复杂地形可单独接入更细的物理仿真。Hiwonder 的 ROS 2 课程提供了 Gazebo 和 PuppyPi URDF 模型的说明。[PuppyPi ROS 2 仿真课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/22.ROS2_Simulation_Course.html)
