# ROS 学习工作台实施说明

本页说明已实现的学习流程、传输接口和验收标准。任务状态见 [工程路线图 L6](roadmap.md#l6-ros-学习工作台)，启动方式见 [README](../README.md#启动-ros-学习工作台)。

## 用户第一次进入工作台

用户在 Mac 浏览器打开首页。机器人即使静止，也能完成第一课。先点“列出话题”，看见执行的命令和系统返回的话题名。选择温度计，读到带时间戳的温度。把模拟环境从 23.5 °C 改为 30 °C，再手写命令读一次。最后发布开灯指令，分别观察命令退出、设备颜色回读和页面上的灯。完成这一轮后再引入需要移动的任务。

首页以“设备与接口、操作、命令与输出”为主。设备列表展示当前配置提供的功能，详情展示接口全名、类型、单位和最近一次采样。无数据时区分等待采样、暂停和断开。每个操作先展示将执行的命令，允许直接执行或放入输入框编辑。历史记录保留实际提交文本和对应输出，可以复制或重新编辑。环境页用数值和时间戳给反馈，巡航页用轨迹，视觉页用图像。现有自由驾驶、地图和原始 JSON 调试器保留独立入口。

## 运行架构

复用一个 Python 仿真实例作为状态来源。一个机器人配置声明设备集合和命名空间。一个学习场景引用一组设备、操作和反馈视图。切换学习页保留机器人状态，重置训练场作为显式操作。相机等高带宽订阅随页面需要创建和释放。

浏览器按钮和键盘输入都向学习命令服务提交命令文本。服务在 Humble 容器中调用真正的 ros2 CLI，CLI 通过 DDS 与 rclpy 适配器交互。适配器经现有 WebSocket 连接到页面正在观察的 Python 实例。Three.js 可继续读现有 9090 接口。不要求使用 rqt、Lichtblick 或真机。

这次选用原生 CLI 作为教学命令的执行依据。这样 QoS、消息类型错误、订阅等待、服务响应等可以由 ROS 返回。可以限制网页接受的命令语法，并在 help 中列出。直接在同一容器终端运行同一命令，是验证按钮和手写输入的对照组。命令子集无需重新实现 ROS 的语义。

## 程序接口与协议 v1

[Python 接口](../sim/learning.py) 定义设备、场景、目录和终端会话。[TypeScript 接口](../src/learning.ts) 对应同一份 JSON。目录生成页面按钮和接口说明。目录描述所选配置的预期设备，执行时 ROS CLI 返回实际发现结果及类型错误。

- 设备 id 在一个机器人配置内稳定且唯一，和显示名分开。每个接口有绝对 ROS 名、操作、类型及可选单位。参数另带所属节点名。场景引用设备 id。解析命名空间后才生成操作的 argv。每个反馈视图通过 source、topic、field_path 和 view 绑定实际消息，例如温度绑定 virtual、/sim/temperature、["temperature"] 和 number。前端按绑定渲染实时读数。湿度原始值若取 0.65，百分比视图须明确乘 100 并标为 65%。虚拟服务若尚无原生类型映射，留在高级调试页。
- 学习页面默认绑定宿主回环地址 127.0.0.1:5175。Vite 将同源 WebSocket /learn 代理到容器网络里的 learning:9190，将 /rosbridge 代理到同一套模拟器的 simulator:9090。常驻适配器读取同一个 simulator:9090。网页通过配置读取 URL。每连接一个前台命令会话，命令 ID 在会话内唯一。对目录查询和中断使用同一连接。
- 按钮以 argv 定义命令，每个参数独占一项。显示时用可逆的 POSIX 引号规则生成文本。后端以相同规则解析按钮和手写文本，按支持的子命令与选项校验后向子进程传 argv。YAML/JSON 消息参数交给 ROS CLI 解析。不提供系统 shell、管道或命令替换。
- 网页命令框默认显示四行。Enter 换行，可直接在参数之间断行，一次提交一条 ROS 命令。按 ⌘ Enter（Mac）、Ctrl Enter 或点击「执行」提交。「再次编辑」会带回原来的换行和缩进。
- 输入非法、重复 ID 或前台忙时返回 error，且不启动命令。接受后依次发 started、零到多个带流名的 output、唯一的 exit。长时间订阅可按 Ctrl+C 或“中断”结束。网页支持 `ros2 param get/set` 和 `ros2 action send_goal --feedback`。发送折跃目标后，Ctrl+C 或“取消目标”让 Humble CLI 请求取消。断线时也会中断会话进程。
- 按请求 ID 关联异步输出。预设有界的命令文本、历史与输出缓冲，超量时显示截断提示。相机图片走既有图像通道。CLI 退出码、服务返回值、设备状态分别呈现，发布成功后以读回话题确认效果。

以下是按钮“读取一次温度”对应的请求和首个事件。手写相同文本应产生相同 argv。stdout 的数值取自当前模拟器。

```json
{"op":"execute","id":"cmd-17","command":"ros2 topic echo --once /puppypi/sim/temperature"}
```

```json
{"op":"started","id":"cmd-17","argv":["ros2","topic","echo","--once","/puppypi/sim/temperature"]}
```

## 自定义指令

在 ROS 2 命令行上方打开「自定义指令」。可以从任意学习场景的操作卡或从命令框点「加入组合」，也可以在编辑器里从空白步骤写起。每个命令步骤支持原有的多行语法，按列表顺序执行。用「上移」「下移」「删除」调整步骤，或添加 0.1–60 秒的等待。等待按浏览器时间计时，暂停仿真时不会让设备继续运动。

在主挂架空闲时，依次加入 Tornado Pack 的「装上 Tornado Pack」「切到同步模式」「两侧转到同一角度」。接着点「添加状态等待」，填写话题 `/sim/mech/state`、字段 `tornado.state`、比较方式「等于」、期望值 `at_target`，超时设为 10 秒。最后加入「读取吊舱关节角」。等待期间会显示当前读数，吊舱到位才读关节角。暂停或降速不会让条件提前通过，超时仍按浏览器时间计算。

状态等待读取工作台 rosbridge 里的话题。字段用点号连接，可用数字下标访问数组，例如 `tornado.position.0`。等于支持文本、数字、布尔值和 `null`，双引号可把 `"true"` 这样的值当作文本。范围比较需要数字。每套组合最多 32 步，命名后可保存到当前浏览器和站点，也可以直接运行草稿。

运行组合会先通过学习终端校验所有命令的语法和大小，再执行第一步。校验不会调用设备，设备状态引起的拒绝仍在实际执行时反馈。逐条输出显示在原终端。失败、等待超时、重置实验或连接中断会停止组合，已执行步骤的效果按仿真状态处理。也可随时点「停止组合」。持续订阅会占住当前步骤，需要自动续跑时用 `ros2 topic echo --once`。运行期间请保持页面打开。

在终端上方点「执行记录」可查看本页最近 5 次组合运行。展开任何一步可读原命令、标准输出和标准错误。状态等待会记录最后的读数或超时原因。校验失败时，其余步骤仍显示「未执行」。组合记录保留当次运行的步骤，即使后来编辑草稿也能回看。刷新页面会清空运行记录，已保存的组合可以重新载入。

## 首个设备配置和学习场景

下表使用默认命名空间 /puppypi，表中相对名称在生成原生命令时加此前缀。/clock 保持全局。温湿度是可配置的教学环境输入，不代表某一款真机的出厂硬件。

| 场景 | 控制或观察的接口 | 用户可验证的结果 |
| --- | --- | --- |
| 温湿度 | sim/environment/set_temperature 和 sim/environment/set_humidity 接收 std_msgs/msg/Float64。sim/temperature 发布 sensor_msgs/msg/Temperature，sim/humidity 发布 sensor_msgs/msg/RelativeHumidity | 温度默认 23.5 °C，允许 −60 至 120 °C。湿度默认 0.50，ROS 值 0–1，对应界面 0–100%。越界及非有限输入保留上次有效值。在原生 ROS 图可从读回值确认设备未改变，适配器日志记录虚拟图返回的校验错误。发布的传感器值带仿真时间戳。 |
| 灯光 | sim/torch 接收 std_msgs/msg/Bool，sim/led/set_color 和 sim/led/color 使用 std_msgs/msg/ColorRGBA | 打开、关闭或设为指定颜色，再从设备读回。RGB 输入是 0–1，设备将其量化为 8 位。灯光不使用透明度，读回 a 固定为 1。 |
| 点阵与蜂鸣 | sim/matrix/set_columns 和 sim/matrix/columns 使用 std_msgs/msg/UInt8MultiArray。sim/buzzer/beep 和 sim/buzzer/frequency 使用 std_msgs/msg/UInt16 | 点阵接收 16 个列字节，按从左到右排列，最低位点亮顶行。蜂鸣接收 100–4000 Hz，保持 1 秒仿真时间后归零。也可发送 0 立即静音。页面显示点阵和当前频率。 |
| 机甲附件 | 装卸服务、参数和遥测、可取消 Action、关节反馈、诊断消息、声道电平、模拟测距和 TF。 | 练习过热恢复、取消折跃、吊舱联动、舱盖排障、扬声器增益和扫描频率。见[机甲附件实验](#机甲附件实验)。 |
| 语音文字模拟 | vocal_detect/enable_wakeup 使用 std_srvs/srv/SetBool。sim/voice、sim/speech/say 和 sim/speech 使用 std_msgs/msg/String | 启用语音命令后向 sim/voice 注入识别文本，例如 `温度`，读回当前温度的播报文本。也可直接提交播报文本。此课程使用文本输入输出。 |
| 动作组 | sim/actions/run 和 sim/actions/state 使用 std_msgs/msg/String。sim/actions/list 和 sim/actions/cancel 使用 std_srvs/srv/Trigger | 列出动作，播放内建的挥手或加载的动作文件，从状态话题和 joint_states 读回执行情况。播放完成或取消后，关节回到普通步态控制。 |
| 巡线巡航 | 复用训练场与现有 line_follow 技能。用 sim/training/load（std_srvs/srv/Trigger）加载训练场，sim/patrol/enable（std_srvs/srv/SetBool）开始或停止巡线。观察 odom、速度与技能状态 | 显式加载训练场后开始巡线，再停止并验证里程计速度归零。通用设备页无需启动巡航。 |
| 雷达与测距 | scan、ultrasonic、imu/data，以及已有传感器参数 | 检查消息类型、采样频率和范围，再改变机器人与障碍物间距并读回。 |
| 相机与识别 | image_raw/compressed、camera_info，用 sim/vision/enable_color_detection（std_srvs/srv/SetBool）控制已有 color_detect 技能，通过虚拟 /sim/vision 的 objects 字段检查结果 | 先订阅图像，再开启颜色或标签识别。显示时间戳、目标列表或空结果，注明数据来自合成场景。首版检测详情标注为虚拟消息。 |
| 手势识别 | sim/gesture 和 sim/gesture/recognized 使用 std_msgs/msg/String。sim/vision/enable_gesture 使用 std_srvs/srv/SetBool | 启用后发布模型识别出的 `wave`，观察最近手势和挥手动作状态。模型应在手势变化时发布标签。 |

标准温度与湿度消息的 variance 为零表示方差未知。使用上游 Humble 定义作为字段和单位依据。[Temperature](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/Temperature.msg) · [RelativeHumidity](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/RelativeHumidity.msg)

点阵采用厂商课程的 16 列布局。蜂鸣器课程用模拟频率反馈表示设备状态，语音课程可练习识别结果分发和播报回读。表中的 `sim/` 话题是工作台教学接口。真机的点阵驱动、声卡和语音固件仍需分别核对。 [PuppyPi ROS 2 传感器课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/29.ROS2_Sensor_Development_Course.html) · [PuppyPi 语音硬件说明](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/12.ROS1_AI_Voice_Interaction_Courses.html)

## 机甲附件实验

打开默认端口 5175 的工作台，进入 **ROS 学习 → 机甲附件**。在 3D 视图上方选择 Super Pack、Fold Booster、Tornado Pack、Armored Pack、Fold Speakers 或 RVF‑25 侦察套件。操作卡可直接执行或将完整命令填入终端编辑。展开配装的「接口」可以查看完整名称和类型。终端可用 `ros2 service list -t`、`ros2 topic list -t` 和 `ros2 action list -t` 发现接口，配装接口默认以 `/puppypi/sim/mech/` 开头。 [打开 ROS 学习工作台](http://127.0.0.1:5175)

3D 装配台使用通用可变战机和项目内建模的六套配件。点击「预览装配」可从当前视角查看所选配件和预设姿态。返回「ROS 实况」后，装卸、开合、旋转和指示灯由模拟器反馈驱动，工具栏显示所选配件是否安装。实验台的 Super、Tornado 和 Armored 共用主挂架。`sim/mech/packs` 发布当前组合。

在页面执行命令会自动回到 ROS 实况。收到挂载状态变化后，模型会将配件移入或移出挂架。共用挂架换装时先移出旧件，左右扬声器可以单独装卸。服务拒绝操作时，模型保持设备反馈的装配。系统启用「减少动态效果」时直接显示装卸结果。

### 机体形态与背包命令

装配台沿用《Macross Frontier》的 **FIGHTER、GERWALK、BATTROID** 命名。ROS 实况下点形态按钮，终端会显示实际运行的命令，订阅同一台模拟器的窗口会一起切换。预览或试玩期间可在本地切换造型。重置实验后回到 FIGHTER。三种形态使用同一份设备状态，变形保留挂载、功率和已开始的实验。[Macross Frontier 官方机体页](https://macross.jp/pages/series?title=macrossf)

```sh
ros2 service call /puppypi/sim/mech/form/set_gerwalk std_srvs/srv/Trigger '{}'
ros2 service call /puppypi/sim/mech/form/set_battroid std_srvs/srv/Trigger '{}'
ros2 service call /puppypi/sim/mech/form/set_fighter std_srvs/srv/Trigger '{}'
ros2 topic echo --once /puppypi/sim/mech/form
```

FIGHTER 的 Gun Pod 在机腹，变形过程中向右手移动。翼炮、Tornado 吊舱和扬声器跟随机翼，背部挂架与胸部各自转动。形态影响装配台造型，现有 PuppyPi 运动、TF 教学坐标和 RVF 校准室仍采用已有仿真模型。

六套配装采用紧凑外壳，通风格栅和色标以贴图呈现。Super Pack 在 FIGHTER 贴于机体上方，变成 BATTROID 时把两只短舱收向双肩后侧。

每套背包都有独立的装卸服务。下面列出挂载后的代表操作。除参数外，接口路径均相对于 `/puppypi/sim/mech/`；每套配装页面都给出完整的可编辑命令。

| 配装 | ROS 操作 | 模型反馈 |
| --- | --- | --- |
| Super Pack | 设置适配器参数 `super_power`，或调用 `display/play_super_salvo` | 双喷口按功率变色，16 枚模型依次离舱（每侧肩舱 8 枚） |
| Fold Booster | 向 `fold/run` 发送 Fold Action 目标 | 充能指示依进度点亮，取消后熄灭 |
| Tornado Pack | 调用 `tornado/set_angles` | 两个翼上吊舱随实测角独立或同步转动 |
| Armored Pack | 调用 `armored/set_open`、`display/play_armored_salvo` | 检修盖开合，4 个独立弹舱共 64 枚模型分批离舱 |
| Fold Speakers | 调用 `speakers/test_left`、`speakers/test_right` | 对应声道的网罩亮起、鼓出，可开启试听 |
| RVF‑25 | 依次调用 `rvf/set_deployed`、`rvf/set_scanning` | 雷达罩升起，扫描扇区随读回的方位角转动 |

### Super Pack 过热与恢复

观察双喷口时，可以先将功率设为 10%，再试 50% 和 100%。焰色随设定功率从橙色经过青蓝变为蓝紫，焰长随实测转速增长。关机或触发过热保护时熄焰，转速表仍会显示转子减速过程。

装上推进器并把 `super_power` 设为 100%。从室温开始，约 3.6 仿真秒达到 75 °C 并触发保护。此时 `super/state` 为 `overheated`，转速下降。将设定功率归零，等温度到 45 °C 或以下，再调用复位和设 40%。可用 `sim/mech/super/power`、`/rpm`、`/temperature` 验证连续遥测，功率值为整数百分比，温度消息带仿真时间。拆卸前需关机、清除故障并等待转速低于 100 rpm。

```sh
ros2 service call /puppypi/sim/mech/super/set_mounted std_srvs/srv/SetBool '{data: true}'
ros2 param set /puppypi/puppypi_sim_adapter super_power 100
ros2 topic echo --once /puppypi/sim/mech/super/temperature
ros2 param set /puppypi/puppypi_sim_adapter super_power 0
# 等温度降至 45 °C 或以下，再执行下面两条。
ros2 service call /puppypi/sim/mech/super/reset_fault std_srvs/srv/Trigger '{}'
ros2 param set /puppypi/puppypi_sim_adapter super_power 40
```

### Fold Booster 取消与重试

装上助推器后发送 Fold 目标。自检需要 0.5 仿真秒，充能时间可设为 2–12 仿真秒。Action 反馈和 `sim/mech/fold/phase`、`sim/mech/fold/progress` 话题来自同一状态。充能时用「取消目标」或 Ctrl+C，原生客户端收到 `CANCELED`，面板回到 `standby`，进度归零。再发一次并等待 `SUCCEEDED`，进度应到 100%。暂停会冻结充能，仍可取消。通过 rosbridge 为机甲状态设置 `throttle_rate` 时，暂停期间的控制操作仍会在节流间隔到期后送达最新状态。重置实验会清空挂架，并结束正在运行的目标。

```sh
ros2 service call /puppypi/sim/mech/fold/set_mounted std_srvs/srv/SetBool '{data: true}'
ros2 action send_goal /puppypi/sim/mech/fold/run puppypi_lab_interfaces/action/Fold '{charge_seconds: 8.0}' --feedback
```

Fold 使用当前学习容器启动时生成的原生接口，外部 ROS 2 客户端需要加载同一接口包。状态机和时间推进在 Python 模拟器内。 [Action 定义](../examples/ros_interfaces/puppypi_lab_interfaces/action/Fold.action) · [设备代码](../sim/mech.py)

### Tornado Pack 吊舱控制

装上 Tornado 后，先用独立模式给左右吊舱设不同角度，再切到同步模式。切换时右侧沿用左侧目标，之后给两侧传不同目标会收到失败响应。两侧每仿真秒最多转动 0.8 rad，角度范围是 −0.65 至 0.65 rad。暂停时目标仍可修改，实际角度在推进仿真时才变化。拆卸前先回中位，等到位状态变为 `at_target`。

```sh
ros2 service call /puppypi/sim/mech/tornado/set_mounted std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/tornado/set_angles puppypi_lab_interfaces/srv/SetNacelleAngles '{left: 0.50, right: -0.35}'
ros2 topic echo --once /puppypi/sim/mech/tornado/joint_states
ros2 topic echo --once /puppypi/tf
ros2 service call /puppypi/sim/mech/tornado/set_synchronized std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/tornado/set_angles puppypi_lab_interfaces/srv/SetNacelleAngles '{left: 0.30, right: 0.30}'
```

`JointState.position` 依次是左右吊舱的实测角，单位为 rad。挂载后，TF 会发布 `mech_fighter` 到 `tornado_left_nacelle` 和 `tornado_right_nacelle` 的变换。原生适配器会为帧名加命名空间。TF 和关节反馈使用同一仿真时间戳，拆下配件后停止发布吊舱变换。角度、速度和挂架限制是本实验的设定值。 [角度服务定义](../examples/ros_interfaces/puppypi_lab_interfaces/srv/SetNacelleAngles.srv) · [Humble JointState](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/JointState.msg)

### Armored Pack 舱盖排障

左右舱盖可单独控制。各用 0.6 仿真秒完成全行程。打开左舱盖后注入卡滞，再尝试关闭。服务会拒绝命令，`DiagnosticArray` 将左侧标为 `ERROR`，右侧仍可操作。解除卡滞后舱盖保持在当前位置，重新发关闭命令才会回到关位。拆卸前需解除故障并关闭两边。

```sh
ros2 service call /puppypi/sim/mech/armored/set_mounted std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/armored/set_open puppypi_lab_interfaces/srv/SetChannel '{channel: left, enabled: true}'
ros2 service call /puppypi/sim/mech/armored/set_jammed puppypi_lab_interfaces/srv/SetChannel '{channel: left, enabled: true}'
ros2 topic echo --once /puppypi/sim/mech/armored/diagnostics
ros2 service call /puppypi/sim/mech/armored/set_jammed puppypi_lab_interfaces/srv/SetChannel '{channel: left, enabled: false}'
ros2 service call /puppypi/sim/mech/armored/set_open puppypi_lab_interfaces/srv/SetChannel '{channel: left, enabled: false}'
```

状态消息带有两侧的开度和故障等级。Humble 的 `DiagnosticStatus.level` 是字节字段，终端回显时可同时查看人类可读的 `message` 字段。 [Humble DiagnosticStatus](https://github.com/ros2/common_interfaces/blob/humble/diagnostic_msgs/msg/DiagnosticStatus.msg)

### Fold Speakers 声道测试

可装卸一对扬声器，也可通过 `set_channel_mounted` 单独操作左右侧。左右测试音分别是 440 Hz 和 660 Hz，各持续 1.4 仿真秒。用 `configure` 修改一个声道的增益和静音，`left/level` 与 `right/level` 分别发布 0–1 的模拟电平。浏览器点击「启用试听」后，根据同一份设备状态在相应声道合成测试音。暂停仿真或离开该页面会静音浏览器试听。

```sh
ros2 service call /puppypi/sim/mech/speakers/set_mounted std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/speakers/configure puppypi_lab_interfaces/srv/ConfigureSpeaker '{channel: left, gain: 0.25, mute: false}'
ros2 service call /puppypi/sim/mech/speakers/test_left std_srvs/srv/Trigger '{}'
ros2 topic echo /puppypi/sim/mech/speakers/left/level
```

测试音较短。要用两个终端观测完整变化，可以先在一个终端订阅电平，再执行测试服务。在网页也可以点测试服务后观察实时反馈。

### RVF‑25 环境测距

安装后展开雷达罩，等状态到 `deployed` 再启动扫描。扫描使用一个固定校准室的墙壁和立柱生成 61 条平面测距数据，网页会画出最近一帧。默认周期为 500 ms，可在 200–2000 ms 范围内按 100 ms 调节。在 1× 仿真速度下，500 ms 和 200 ms 分别对应约 2 Hz 和 5 Hz。

```sh
ros2 service call /puppypi/sim/mech/rvf/set_mounted std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/rvf/set_deployed std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/rvf/set_scanning std_srvs/srv/SetBool '{data: true}'
ros2 service call /puppypi/sim/mech/rvf/set_period puppypi_lab_interfaces/srv/SetScanPeriod '{period_ms: 200}'
ros2 topic hz /puppypi/sim/mech/rvf/scan
ros2 topic echo --once /puppypi/tf
```

扫描的 `LaserScan` 帧为 `rvf_radar`。TF 链是 `mech_fighter → rvf_mast → rvf_radar`，包含雷达罩升降和旋转，扫描与当次 TF 使用同一仿真时间戳。停止扫描后可收起雷达罩，等状态回到 `stowed` 再拆卸。 [Humble LaserScan](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/LaserScan.msg)

### 发射演出与舱门

进入「机甲附件 → Super Pack」，点「试玩齐射」看 16 枚微型导弹依次离舱，每侧肩舱装载 8 枚。Armored Pack 的「试玩重装齐射」会让 4 个弹舱中的 64 枚模型分批向左右离舱。可暂停共享仿真，观察每条弧形尾迹从亮橙色过渡到浅灰，再逐渐消散。

在「发射演出与舱门」点「试玩机炮」，Gun Pod 和两门翼下机炮会错开打出短曳光。点「试玩侧置光束」，发光镜片先蓄光，随后伸出白色束芯与青色外晕。光束组件固定在机身右下侧的短支架上，三种形态都避开座舱中线。翼下机炮和重光束是工作台自定义配装。共享仿真中执行「触发镭射灯效」可播放同一段 1.2 仿真秒的光束演出，「熄灭灯效」可提前结束。

要让另一个连接同一仿真器的工作台也看到效果，两边都选「ROS 实况」。在 Super Pack 页面执行「装上 Super Pack」和「播放16枚微型导弹齐射」，或装上 Armored Pack，执行「播放64枚重装导弹齐射」。这两套配件共用主挂架。空机也能在「发射演出与舱门」执行「播放机炮短点射」。三个动画共用片名与进度反馈。

```sh
ros2 service call /puppypi/sim/mech/display/play_super_salvo std_srvs/srv/Trigger '{}'
ros2 service call /puppypi/sim/mech/display/play_armored_salvo std_srvs/srv/Trigger '{}'
ros2 service call /puppypi/sim/mech/display/play_gunpod_burst std_srvs/srv/Trigger '{}'
ros2 topic echo --once /puppypi/sim/mech/display/clip
ros2 topic echo --once /puppypi/sim/mech/display/progress
```

模拟器保留最近片名和 0–1 的进度，1 表示播放完毕。重复播放从头开始，选择新片段会替换旧片段。暂停后可单步检查姿态。中途加入的观察者从当前进度开始。拆下正在播放齐射的背包会清除它的演出，重置实验会清空播放状态。

Armored 的多舱外观参考 VF-25S 模型。四组弹舱与 64 枚是工作台的演出编排，检修舱盖仍跟随各自的 ROS 开度。旧的 `play_pulse_burst` 服务兼容播放机炮短点射。 [万代 VF-25S Armored Messiah](https://tamashiiweb.com/item/1097/)

舱门在 0.6 仿真秒内从全关到全开，开度话题值为 0–1。装饰灯效亮 1.2 仿真秒，发送 false 可熄灭。重置后舱门关闭、灯效熄灭。

```sh
ros2 service call /puppypi/sim/mech/bay/set_open std_srvs/srv/SetBool '{data: true}'
ros2 topic echo --once /puppypi/sim/mech/bay/opening
ros2 topic pub --once /puppypi/sim/mech/light/pulse std_msgs/msg/Bool '{data: true}'
```

## 导入本地动作文件

把文件放入仓库的 `action-groups/` 目录。首次运行 `docker compose -f compose.yaml -f compose.dev.yaml up -d learning-web` 会挂载目录，之后重启 `simulator` 服务即可重新读取文件。直接运行 Python 时可用 `uv run python -m sim --action-groups ./action-groups`。文件从本地目录只读加载，场景重置后仍可调用。当前支持扩展名为 `.d6a` 或 `.d6ac` 的八路 PWM SQLite 数据库。读取 `ActionGroup` 表的 `Index`、`Time`（毫秒）和 `Servo1` 至 `Servo8`（500–2500），按帧序号排序并在仿真时间上插值。目录里有不符合此布局的文件时，启动会报告文件名和原因。

在“动作组”点击“列出可运行的动作”，把“播放挥手”的命令中的 `wave` 改为文件名去掉扩展名后的部分。例如 `{data: lesson}` 对应 `lesson.d6ac`。可在 ROS 命令行读取 `joint_states`，也可从 3D 视图观察关节变化。关节方向和角度采用仿真映射，真实舵机零点及其他厂商数据库布局仍需独立验证。

### 足端坐标练习

点击“播放足端坐标示例”可执行内置的 `foot_reach`，观察左前腿伸出、保持并收回。也可在 `action-groups/` 保存自己的 `reach.feet.json`。每帧以髋关节为原点，指定四只脚的 `[x, z]`（厘米），x 向前，范围为 −15 至 15，z 向上，范围为 −15 至 −1。`[0, -10]` 对应示例的中立姿态。模拟器用与 `/sim/kinematics` 相同的逆运动学求解每帧目标，再按帧时长插值关节角。

```json
{
  "format": "puppypi-lab-feet-v1",
  "frames": [
    {
      "duration_ms": 700,
      "feet_cm": {
        "front_left": [4, -8], "front_right": [0, -10],
        "rear_left": [0, -10], "rear_right": [0, -10]
      }
    }
  ]
}
```

厘米单位、坐标范围和每帧时长参考厂商坐标模式课程。`.feet.json` 是工作台格式。拿到厂商坐标模式导出后，可用下列命令只读查看 SQLite 表名和列定义，为新增兼容格式提供依据。 [PuppyPi ROS 2 动作编辑课程](https://wiki.hiwonder.com/projects/PuppyPi/en/latest/docs/21.ROS2_PC_Software_Action_Editing_Course.html#_21-4-coordinate-mode-introduction)

```sh
uv run python -m sim.action_groups ./Lean_forward.d6ac
```

## 接入外部视觉和语音

外部视觉节点订阅 `image_raw` 的 `sensor_msgs/msg/Image`（RGB8，使用传感器 QoS），向 `sim/vision/model_result` 发布 `std_msgs/msg/String`。使用图像消息的时间戳，按从左上到右下的顺序填写归一化像素框。空数组表示该帧无目标。以下为消息的 `data` 字符串内容。

```json
{"model":"my_detector","stamp":{"sec":4,"nanosec":100000000},"detections":[{"label":"block","score":0.92,"bbox":[0.2,0.3,0.6,0.7]}]}
```

通过校验的结果在 `sim/vision/external_result` 读回，并显示在“相机与识别”场景。它与合成场景目标分别显示。参考节点从实际图像算红色像素区域，分数是区域内红色像素占比。可以在已启动的开发工作台里运行它，默认命名空间如下。

```sh
docker compose -f compose.yaml -f compose.dev.yaml exec learning bash -lc \
  'source /opt/ros/humble/setup.bash && python -m examples.ros2_camera_detector --ros-args -r __ns:=/puppypi'
```

外部 ASR 向 `sim/speech/asr_result` 发布转写文本，`sim/speech/heard` 保留最近的识别结果。启用语音命令后，发送“温度”会触发一次播报请求。直接向 `sim/speech/say` 发文本也会触发该事件。合成器应订阅 `sim/speech/tts_request`，每次请求发表一次，迟到的订阅者从下一条请求开始接收。`sim/speech` 保留播报文本供查看。上述接口都使用 `std_msgs/msg/String`。

在 macOS 上可以从工作台的 WebSocket 接入本机语音工具。转写示例需要手动提供已安装的 `whisper-cli`、本地模型和短 WAV 文件。播报示例使用系统 `say`。

```sh
uv run python -m examples.local_speech speak
uv run python -m examples.local_speech transcribe ./query.wav --model ./ggml-base.bin --language zh
```

第一条命令保持运行时，可以从网页点击“提交播报文本”，或在另一个终端运行转写命令。默认连接 `ws://127.0.0.1:5175/rosbridge`。手势课接收模型输出的标签，模型权重和识别精度由外部节点决定。 [whisper.cpp CLI 参数](https://github.com/ggml-org/whisper.cpp/blob/master/examples/cli/cli.cpp)

## 验收顺序

1. **L6-01，先打通常驻原生图。** 在 Compose 增加可选学习服务，复用 Humble 镜像与现有适配器。明确模拟器 URL、命名空间和 DDS 域。外部测试客户端和工作台必须连接同一仿真实例。验收时由容器 CLI 读取 odom、发布一次速度指令，并在网页所用的 9090 读到同一次状态变化。保留已有轻量启动和独立测试实例。
2. **L6-02，注册设备。** 以 Python 目录为单一来源，导出 v1 目录。先覆盖温度、湿度、灯、相机、雷达，再绑定课程。用一个精简配置和两个不同命名空间检查无硬编码路径、无悬空设备引用。页面不得为缺失设备显示可执行按钮。
3. **L6-03，做通第一课。** 在 PuppyPi 模型中增加湿度，复用温度、灯和重置逻辑。在适配器转发标准消息，控制和回读分别映射，不将命令直接写入 UI 的传感器读数。测试默认值、边界、非法输入、重置、时间戳和两个客户端读到相同状态。验证原生 CLI 与既有 WebSocket 可交叉写读。
4. **L6-04，执行学习命令。** 首批支持 node list、topic list -t、topic info/type/echo/hz、topic pub --once、service list/type/call、action list，提供准确 help。验收引号内含空格的消息、未知接口、错误类型、一次回显、持续输出、中断、断线和重新连接。原生 Humble 负责运行这些命令，服务提供会话与输出转换。
5. **L6-05，交付首页。** 复用 React、Ant Design 和现有反馈通道。首页默认显示发现、环境、灯光学习流程。按钮预览、执行记录、手写重试共享命令入口。对照同一命令的 argv、返回数据与设备状态，另测后端未启动、重连、仿真暂停。验收时设备静止即可完成整课。
6. **L6-06，扩展课程。** 为巡线、雷达、相机和识别各补一套场景描述及反馈视图。课程按钮走同一命令执行路径，复用已有设备和场景。验证来回切换不会产生第二台机器人、意外重置或遗留相机订阅。运动技能的开始、停止和跨页活动状态都要可见。再考虑新机器人配置和进阶算法实验。

每项按“实现指定接口 → 加入对应容器断言 → 更新路线图勾选及 TODO”提交。下列示例覆盖 L6-03 至 L6-05 的关键操作。启动后的原生终端和网页按钮应该可以使用相同的绝对话题名称。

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

## 重映射原生 ROS 2 接口

用 `PUPPYPI_LEARNING_REMAPS` 给工作台指定一份 JSON 映射。适配器和网页的 ROS 命令目录共同读取它。源名称使用模拟器定义的完整路径，例如 `/scan`、`/cmd_vel` 和 `/sim/patrol/enable`。目标名称以 `/` 开头时按绝对 ROS 名称使用，否则在所选机器人命名空间下解析。

```sh
PUPPYPI_LEARNING_NAMESPACE=lab/demo \
PUPPYPI_LEARNING_REMAPS='{"/scan":"sensors/lidar","/cmd_vel":"/operator/drive","/sim/patrol/enable":"courses/patrol"}' \
docker compose -f compose.yaml -f compose.dev.yaml up -d --no-build --pull never learning-web
```

此时雷达按钮会生成 `ros2 topic echo --once /lab/demo/sensors/lidar`，速度订阅位于 `/operator/drive`，巡线服务位于 `/lab/demo/courses/patrol`。浏览器仍从虚拟 `/scan` 读回。同一份雷达消息的 `frame_id` 仍由机器人命名空间决定，此处为 `lab/demo/laser`。`/clock` 保持全局。

配置随容器环境加载，调整后重新执行 `up -d`。源名指向未启用接口、两个接口使用同一目标，或规则试图改动 `/clock` 时，启动会报告原因。重映射保留消息类型，类型不同的接口需要另行转换。 [接口清单与对比方法](../README.md#真机与模拟器接口核对)

## 验证入口

`docker compose run --build --rm learning-test` 走 Vite 的 HTTP 和两个 WebSocket 路径，用真实 Humble CLI 验证课程。机甲用例覆盖过热恢复、暂停中取消折跃及再次完成、吊舱独立与同步控制、舱盖故障诊断、声道电平和 RVF 扫描及 TF。报告见 `runs/learning-validation/report.json`。浏览器可以用按钮和手写命令对照终端记录与实际读数。

现有基线命令为 `docker compose run --build --rm test`，包含前端构建、虚拟 ROS 图、线协议和路线图检查。原生 SLAM 回归入口为 `docker compose run --build --rm ros2-test`。
