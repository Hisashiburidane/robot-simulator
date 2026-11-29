# ROS 学习工作台实施说明

本文是下一轮开发的接口约定。任务状态统一维护在 [工程路线图 L6](roadmap.md#l6-ros-学习工作台当前优先)。下面带有“拟定”的界面、端口和命令示例用于实现验收。当前版本的启动方式仍见 [README](../README.md)。

## 用户第一次进入工作台

用户在 Mac 浏览器打开首页。机器人即使静止，也能完成第一课。先点“列出话题”，看见执行的命令和系统返回的话题名。选择温度计，读到带时间戳的温度。把模拟环境从 23.5 °C 改为 30 °C，再手写命令读一次。最后发布开灯指令，分别观察命令退出、设备颜色回读和页面上的灯。完成这一轮后再引入需要移动的任务。

首页以“设备与接口、操作、命令与输出”为主。设备列表展示当前配置提供的功能，详情展示接口全名、类型、单位和最近一次采样。无数据时区分等待采样、暂停和断开。每个操作先展示将执行的命令，允许直接执行或放入输入框编辑。历史记录保留实际提交文本和对应输出，可以复制或重新编辑。环境页用数值和时间戳给反馈，巡航页用轨迹，视觉页用图像。现有自由驾驶、地图和原始 JSON 调试器保留独立入口。

## 现状和差距

| 当前可复用的入口 | 后续工作 |
| --- | --- |
| [Python 运行时](../sim/runtime.py) 和 [PuppyPi 设备](../sim/puppy.py) 共用仿真时钟、位置、场景和设备状态 | 提取配置描述，按需复用已有实现。首个配置使用 PuppyPi，再通过配置声明教学扩展传感器。 |
| [虚拟 ROS 图](../sim/protocol.py) 支持话题、服务、动作和查询。现有 [接口调试器](../src/RosLab.tsx) 操作这个图 | 标出每个入口所连的图。在学习页运行标准命令，在高级调试页查看虚拟接口。两者操作同一台仿真设备，但发现的节点与接口集合可以不同。 |
| [Humble 适配器](../examples/ros2_adapter.py) 已转发雷达、里程计、关节、触摸、IMU 和可选相机，已接收速度命令 | 正常使用时也要能持续连接网页的模拟器。加入环境传感器、灯光和课程所需的接口，按实际映射显示可用性。 |
| 温度已有 /sim/temperature，/sim/fixtures 可以注入温度。/sim/torch 可以控制灯，/sim/puppy 含实际 RGB | 温度尚未转发到原生图。补相对湿度和独立的颜色反馈话题，使读、写、回读均可通过标准 CLI 观察。 |
| [场景界面](../src/main.tsx) 和 [仿真实验](../sim/experiments.py) 已有训练场、巡线、雷达和合成视觉 | 用相同设备配置和命令入口组织课程。算法的输入、输出和局限放到相应场景。 |

## 拟定架构

复用一个 Python 仿真实例作为状态来源。一个机器人配置声明设备集合和命名空间。一个学习场景引用一组设备、操作和反馈视图。切换学习页保留机器人状态，重置训练场作为显式操作。相机等高带宽订阅随页面需要创建和释放。

浏览器按钮和键盘输入都向学习命令服务提交命令文本。服务在 Humble 容器中调用真正的 ros2 CLI，CLI 通过 DDS 与 rclpy 适配器交互。适配器经现有 WebSocket 连接到页面正在观察的 Python 实例。Three.js 可继续读现有 9090 接口。不要求使用 rqt、Lichtblick 或真机。

这次选用原生 CLI 作为教学命令的执行依据。这样 QoS、消息类型错误、订阅等待、服务响应等可以由 ROS 返回。可以限制网页接受的命令语法，并在 help 中列出。直接在同一容器终端运行同一命令，是验证按钮和手写输入的对照组。命令子集无需重新实现 ROS 的语义。

## 程序接口与协议 v1（拟定）

[Python 接口](../sim/learning.py) 定义设备、场景、目录和终端会话。[TypeScript 接口](../src/learning.ts) 对应同一份 JSON。实现时用一份目录生成页面按钮和接口说明。目录描述预期设备，在线发现结果决定当前可执行的操作。

- 设备 id 在一个机器人配置内稳定且唯一，和显示名分开。每个接口有绝对 ROS 名、操作、类型及可选单位。参数另带所属节点名。场景引用设备 id。解析命名空间后才生成操作的 argv。每个反馈视图通过 source、topic、field_path 和 view 绑定实际消息，例如温度绑定 virtual、/sim/temperature、["temperature"] 和 number。前端显示单位用摄氏度。湿度原始值若取 0.65，百分比视图须明确乘 100 并标为 65%。虚拟服务若尚无原生类型映射，留在高级调试页。
- 学习服务拟绑定宿主回环地址，WebSocket 地址默认为 ws://127.0.0.1:9190/learn，端口可配置。已有 9090 继续承载仿真协议。网页通过配置读取 URL。每连接一个前台命令会话，命令 ID 在会话内唯一。对目录查询和中断使用同一连接。
- 按钮以 argv 定义命令，每个参数独占一项。显示时用可逆的 POSIX 引号规则生成文本。后端以相同规则解析按钮和手写文本，按支持的子命令与选项校验后向子进程传 argv。YAML/JSON 消息参数交给 ROS CLI 解析。不提供系统 shell、管道或命令替换。
- 输入非法、重复 ID 或前台忙时返回 error，且不启动命令。接受后依次发 started、零到多个带流名的 output、唯一的 exit。长时间订阅可按 Ctrl+C 或“结束订阅”中断。断开时回收该连接的命令进程及订阅。中断等待动作结果与向机器人取消动作是两次不同的操作。
- 按请求 ID 关联异步输出。预设有界的命令文本、历史与输出缓冲，超量时显示截断提示。相机图片走既有图像通道。CLI 退出码、服务返回值、设备状态分别呈现，发布成功后以读回话题确认效果。

以下是按钮“读取一次温度”对应的请求和首个事件。手写相同文本应产生相同 argv。stdout 的数值取自当前模拟器。

```json
{"op":"execute","id":"cmd-17","command":"ros2 topic echo --once /puppypi/sim/temperature"}
```

```json
{"op":"started","id":"cmd-17","argv":["ros2","topic","echo","--once","/puppypi/sim/temperature"]}
```

## 首个设备配置和学习场景（拟定）

下表使用默认命名空间 /puppypi，表中相对名称在生成原生命令时加此前缀。/clock 保持全局。温湿度是可配置的教学环境输入，不代表某一款真机的出厂硬件。

| 场景 | 控制或观察的接口 | 用户可验证的结果 |
| --- | --- | --- |
| 温湿度 | sim/environment/set_temperature 和 sim/environment/set_humidity 接收 std_msgs/msg/Float64。sim/temperature 发布 sensor_msgs/msg/Temperature，sim/humidity 发布 sensor_msgs/msg/RelativeHumidity | 温度默认 23.5 °C，允许 −60 至 120 °C。湿度默认 0.50，ROS 值 0–1，对应界面 0–100%。越界及非有限输入保留上次有效值并报告错误。发布的传感器值带仿真时间戳。 |
| 灯光 | sim/torch 接收 std_msgs/msg/Bool，sim/led/color 发布 std_msgs/msg/ColorRGBA | 打开和关闭分别读回白色和黑色。颜色从设备实际 RGB 归一化到 0–1，由同一设备状态驱动页面指示灯。 |
| 巡线巡航 | 复用训练场与现有 line_follow 技能。拟用 sim/training/load（std_srvs/srv/Trigger）加载训练场，sim/patrol/enable（std_srvs/srv/SetBool）开始或停止巡线。观察 odom、速度与技能状态 | 显式加载训练场后开始巡线，再停止并验证里程计速度归零。通用设备页无需启动巡航。 |
| 雷达与测距 | scan、ultrasonic、imu/data，以及已有传感器参数 | 检查消息类型、采样频率和范围，再改变机器人与障碍物间距并读回。 |
| 相机与识别 | image_raw/compressed、camera_info，拟用 sim/vision/enable_color_detection（std_srvs/srv/SetBool）控制已有 color_detect 技能，通过虚拟 /sim/vision 的 objects 字段检查结果 | 先订阅图像，再开启颜色或标签识别。显示时间戳、目标列表或空结果，注明数据来自合成场景。首版检测详情标注为虚拟消息。 |

标准温度与湿度消息的 variance 为零表示方差未知。使用上游 Humble 定义作为字段和单位依据。[Temperature](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/Temperature.msg) · [RelativeHumidity](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/RelativeHumidity.msg)

## 给实现者的任务顺序

1. **L6-01，先打通常驻原生图。** 在 Compose 增加可选学习服务，复用 Humble 镜像与现有适配器。明确模拟器 URL、命名空间和 DDS 域。外部测试客户端和工作台必须连接同一仿真实例。验收时由容器 CLI 读取 odom、发布一次速度指令，并在网页所用的 9090 读到同一次状态变化。保留已有轻量启动和独立测试实例。
2. **L6-02，注册设备。** 以 Python 目录为单一来源，导出 v1 目录。先覆盖温度、湿度、灯、相机、雷达，再绑定课程。用一个精简配置和两个不同命名空间检查无硬编码路径、无悬空设备引用。页面不得为缺失设备显示可执行按钮。
3. **L6-03，做通第一课。** 在 PuppyPi 模型中增加湿度，复用温度、灯和重置逻辑。在适配器转发标准消息，控制和回读分别映射，不将命令直接写入 UI 的传感器读数。测试默认值、边界、非法输入、重置、时间戳和两个客户端读到相同状态。验证原生 CLI 与既有 WebSocket 可交叉写读。
4. **L6-04，执行学习命令。** 首批支持 node list、topic list -t、topic info/type/echo/hz、topic pub --once、service list/type/call、action list，提供准确 help。验收引号内含空格的消息、未知接口、错误类型、一次回显、持续输出、中断、断线和重新连接。原生 Humble 负责运行这些命令，服务提供会话与输出转换。
5. **L6-05，交付首页。** 复用 React、Ant Design 和现有反馈通道。首页默认显示发现、环境、灯光学习流程。按钮预览、执行记录、手写重试共享命令入口。对照同一命令的 argv、返回数据与设备状态，另测后端未启动、重连、仿真暂停。验收时设备静止即可完成整课。
6. **L6-06，扩展课程。** 为巡线、雷达、相机和识别各补一套场景描述及反馈视图。课程按钮走同一命令执行路径，复用已有设备和场景。验证来回切换不会产生第二台机器人、意外重置或遗留相机订阅。运动技能的开始、停止和跨页活动状态都要可见。再考虑新机器人配置和进阶算法实验。

每项按“实现指定接口 → 加入对应容器断言 → 更新路线图勾选及 TODO”提交。下列示例是 L6-03 至 L6-05 的目标验收脚本片段，等待实现后执行。启动后的原生终端和网页按钮应该可以使用相同的绝对话题名称。

```sh
ros2 node list
ros2 topic list -t
ros2 topic info /puppypi/sim/humidity
ros2 topic pub --once /puppypi/sim/environment/set_humidity std_msgs/msg/Float64 '{data: 0.65}'
ros2 topic echo --once /puppypi/sim/humidity
ros2 topic pub --once /puppypi/sim/torch std_msgs/msg/Bool '{data: true}'
ros2 topic echo --once /puppypi/sim/led/color
```

采集新消息时按条件等待下一次采样，例如 humidity 达到 0.65 或 LED 全白。已有的 ROS 2 验收在独立模拟器上运行，新增学习验收还需验证浏览器使用的那一实例。容器测试不依赖真机或场地，UI 交互由用户在本机浏览器打开检查。继续使用 pnpm、Python/uv 和 Git；Rust 后端和固件校准留在原路线图。

## 交接与验证入口

先读本页和 L6 路线图，再取一个编号实现。首个可用版本覆盖 L6-01 至 L6-05，第一课的退出条件是用户通过按钮和手写命令各完成一次相同的设备操作，并且能从回读值说明操作结果。L6-06 可按课程独立提交，全部课程验收后再勾选。

| 任务 | 主要修改位置 | 验证位置 |
| --- | --- | --- |
| L6-01 | compose.yaml、Dockerfile.ros2、examples/ros2_adapter.py | 复用 examples/ros2_smoke_test.py 的传感器与控制验证。单独覆盖学习服务启动、停止和重连，避免让日常学习依赖一次性测例。 |
| L6-02、03 | sim/learning.py、sim/puppy.py、examples/ros2_adapter.py | tests/ 下验证目录引用、设备重置和错误输入。原生集成用例验证完整话题名、类型和跨客户端读写。 |
| L6-04 | sim/learning.py 的会话契约、Humble 容器里的独立服务入口 | tests/ 下验证解析及会话生命周期，Humble 容器执行真实命令，并比较原生 CLI 的字段和退出码。 |
| L6-05、06 | src/learning.ts、src/main.tsx、src/RosLab.tsx、src/useSimulation.ts | 容器检查前端类型和构建。用相同请求测试按钮与回车的执行路径，并记录浏览器手动验收步骤及预期反馈。 |

现有基线命令为 `docker compose run --build --rm test`。原生 ROS 2 回归入口为 `docker compose run --build --rm ros2-test`。新增学习测试应接入现有 validation 清单机制并记录容器命令。路线图、验收证据和 TODO 在同一提交中更新。单独的设计提交不关闭功能任务。
