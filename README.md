# PuppyPi Lab

在 Mac 上用一台虚拟机器人学习 ROS。先练习发现接口、手写命令、读取设备和观察反馈，再进入巡航、视觉、建图和导航。独立的 Python 进程模拟机器人及其传感器，并提供 rosbridge WebSocket 接口。网页、Python 脚本和其他 rosbridge 客户端可以同时连接。

学习模式在浏览器中运行原生 ROS 2 Humble 命令。按钮生成可编辑的命令，命令输出和设备反馈都能看到。架构与课程说明见 [学习工作台实施说明](docs/learning-workbench.md)，任务状态见 [工程路线图](docs/roadmap.md)。

## 启动 ROS 学习工作台

```sh
docker compose up --build learning-web
```

打开 [ROS 学习工作台](http://127.0.0.1:5175)。先在「发现接口」列出节点和话题，再去「温湿度」读取或调整数据。长时间运行的 `ros2 topic echo` 或 `ros2 topic hz` 可以在输入框用 Ctrl+C 或「中断」结束。「雷达与测距」「相机与识别」和「巡线」使用同一台虚拟机器人。宿主端口可通过 `PUPPYPI_LEARNING_WEB_PORT` 修改。

VF‑25 配装练习在 **ROS 学习 → 机甲附件**。选中一套配装后，操作卡会列出 ROS 2 命令，可直接执行或编辑。 [六套配装的实验步骤](docs/learning-workbench.md#机甲附件实验)

若要在原生终端对照执行，可以进入学习容器。两边都默认使用 `/puppypi` 命名空间，并读写同一份状态。

```sh
docker compose exec learning bash -c 'source /opt/ros/humble/setup.bash && source /tmp/puppypi-ros-interfaces/install/local_setup.bash && exec bash'
ros2 topic echo --once /puppypi/sim/temperature
```

测试使用同一个 Vite 入口，依次验证原生 CLI、仿真状态和浏览器使用的 WebSocket。

```sh
docker compose run --build --rm learning-test
```

### 本地迭代，无需重建镜像

开发学习工作台时，用同一套基础镜像启动源码挂载模式。如果已有学习容器，首次切换会重建容器以加载挂载配置，并重置仿真状态。

```sh
docker compose -f compose.yaml -f compose.dev.yaml up -d learning-web
```

- 改 `src/` 下的前端代码或样式，Vite 会更新浏览器页面。
- 改模拟器的运动、传感器或虚拟接口，用 `docker compose -f compose.yaml -f compose.dev.yaml restart simulator`。机器人状态会重置，网页和学习适配器会自动重连。
- 改学习命令、设备目录或原生 ROS 2 适配器，用 `docker compose -f compose.yaml -f compose.dev.yaml restart learning`。正在执行的命令会中断，模拟器继续运行。改动同时影响两个服务时，可以在 `restart` 后同时列出 `simulator learning`。
- 学习容器启动时会用 colcon 从 `examples/ros_interfaces/` 生成折跃 Action 和配件服务。源码挂载模式下，修改接口定义后重启 `learning` 即可。
- 改依赖清单、锁文件或 Dockerfile 时，再给启动命令加 `--build`。改 Compose 的环境变量、挂载或端口时，重新运行 `up -d` 应用配置。

如果学习测试的镜像已构建，先用两个 Compose 文件启动工作台，再跑验收。若现有工作台是用单个 `compose.yaml` 创建的，第一条命令会重建相关容器以应用源码挂载，并复用现有镜像。测试会重置仿真并运行课程操作。报告会列出缺少的课程或接口。

```sh
docker compose -f compose.yaml -f compose.dev.yaml up -d --no-build learning-web
docker compose -f compose.yaml -f compose.dev.yaml run --rm --no-deps learning-test
```

## 启动独立仿真工作台

需要 Docker Engine 和 Docker Compose。独立 `simulator` 服务使用 Python 和 uv 锁定依赖。网页开发及前端构建另用 Node 22 和 pnpm 12.23.0。

```sh
docker compose up --build dev
```

打开 [机器人实验台](http://127.0.0.1:5173)。源码目录挂载进容器。改前端后浏览器会更新。改 Python 后执行 `docker compose restart dev`。

运行容器内的前端构建、Python 单元/集成测试、WebSocket 线协议测试和路线图一致性检查：

```sh
docker compose run --build --rm test
docker compose down
```

测试容器会启动同一 Compose 网络里的独立模拟器，因此线协议测试不依赖宿主机上的 Python 环境或手工启动服务。测试结束后执行 `docker compose down` 清理依赖容器。

## 本机启动

不使用容器时，需要 Node.js 22.12+、pnpm 和 uv。Python 3.10+ 及仿真依赖由 uv 管理。

```sh
pnpm install
pnpm dev
```

本机模式默认 WebSocket 地址同样为 `ws://127.0.0.1:9090`。

只想先看效果时，可以在 `pnpm build` 后运行 `uv run python scripts/export_preview.py`，然后用浏览器打开 `dist/puppypi-preview.html`。这个文件自带 Python 仿真录制的仓库巡行数据，支持暂停、重播、调整视角和切换激光束。

- 在「机器人与设备」或「雷达与 SLAM」中，按住 **W / S** 前后移动、**A / D** 转向、**Q / E** 横移，按 **Space** 停止。也可以按住页面上的方向按钮。
- 先在仓库用理想参数驾驶，再切到有干扰，或单独增加里程计漂移。观察参考地图上的墙体重影，以及仿真真值与里程计轨迹的偏差。
- 长走廊的平行墙面提供了更难的定位条件。沿走廊轴向匀速移动时，连续的扫描往往相似。
- 「参考」地图用里程计投影扫描。「SLAM」默认显示内置扫描匹配产生的 `/map`。有外部算法发布地图时，界面会改用外部输出。
- 场景选择器旁可以切换机器人外观。内置可变战机支持FIGHTER、GERWALK 和 BATTROID 三种形态。RobotExpressive 和毅力号火星车在选中后从网上加载，界面会显示来源。所有外观共享 PuppyPi 的平面运动、碰撞和传感器。[Three.js RobotExpressive](https://github.com/mrdoob/three.js/tree/dev/examples/models/gltf/RobotExpressive) · [NASA 毅力号模型](https://science.nasa.gov/3d-resources/mars-2020-perseverance-rover/)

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

独立仿真模式默认打开「ROS 工作台」。可以查看节点、选择话题订阅或发布消息，也可以用 JSON 调用服务和发送动作目标。先订阅 `/sim/state` 查看仿真状态，或者向 `/sim/run_action` 发送坐下目标，在下方 3D 视图里观察动作。顶部可以复制 WebSocket 地址，方便外部客户端接入。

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

仿真主要覆盖接口和控制流程。运动是平面模型，台阶、步态和夹爪使用简化运动学。相机为合成图像，人脸与手势可用测试输入。厂商 APP、硬件 SDK、物理舵机与 WonderEcho 固件课程使用真机环境。动作组支持内置动作、八路 PWM SQLite 文件、足端坐标 JSON 和姿态关键帧。真实 SLAM Toolbox、AMCL、Nav2 和外部语音模型可由算法节点或 ROS 2 适配器接入。 [动作文件与导入方式](docs/learning-workbench.md#导入本地动作文件)

## 接入原生 ROS 2

在能访问仿真 WebSocket 的 ROS 2 环境里运行下列命令。创建虚拟环境时用该 ROS 发行版支持的系统 Python。例如，Ubuntu 上的 ROS 2 Humble 使用 Ubuntu 22.04 的系统 Python。下面的适配器进程负责把 WebSocket 消息转成原生 ROS 2 消息。

```sh
source /opt/ros/humble/setup.bash
uv venv --python /usr/bin/python3 --system-site-packages .venv-ros
UV_PROJECT_ENVIRONMENT=.venv-ros uv sync --frozen --python /usr/bin/python3 --no-install-project
source .venv-ros/bin/activate
ros2 launch examples/puppypi_sim.launch.py namespace:=puppypi url:=ws://127.0.0.1:9090
```

另开终端，加载相同的 ROS 2 环境后，检查话题并启动已安装的 SLAM Toolbox。

```sh
ros2 topic echo --once /puppypi/scan --qos-reliability best_effort
ros2 run tf2_ros tf2_echo puppypi/odom puppypi/laser --ros-args \
  -r /tf:=/puppypi/tf -r /tf_static:=/puppypi/tf_static
ros2 launch examples/slam_toolbox_sim.launch.py
```

在浏览器驾驶机器人后，切到「SLAM」看地图。也可以在同一个 ROS 图启动 RViz，预设会显示 `puppypi/map` 坐标下的地图、激光和 TF。

```sh
rviz2 -d examples/puppypi-slam.rviz --ros-args -p use_sim_time:=true \
  -r /tf:=/puppypi/tf -r /tf_static:=/puppypi/tf_static
```

算法节点使用全局仿真时钟 `/clock`，适配器使用系统时间持续读取 WebSocket。适配器按 Sensor Data QoS 发布扫描和 IMU，并以 Transient Local 发布静态 TF。启动适配器时可用 `camera:=true` 转发相机和标定。重置仿真时钟后，重新启动 SLAM Toolbox 可从空地图开始。

上述适配器接收 `/puppypi/cmd_vel`。启动时用 `cmd_topic:=/cmd_vel_nav` 可以练习 Hiwonder 示例里的控制话题，ROS 侧仍带 `/puppypi` 前缀。转到真机时，用 `ros2 topic list -t` 检查所用镜像的名称与类型，再做话题重映射。[PuppyPi 雷达课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/30.ROS2_Lidar_Course.html) · [PuppyPi SLAM 课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/31.ROS2_SLAM_Mapping_Course.html)

### 真机与模拟器接口核对

PuppyPi 在热点直连模式下的默认地址是 `192.168.149.1`，局域网模式的地址可以在 WonderPi 里长按机器人图标查看。需要核对接口时，在厂商镜像的 ROS 2 终端中加载工作区，运行只读采集脚本。可用 `--hardware` 和 `--firmware` 记录已确认的型号和版本。 [Hiwonder 连接及 ROS 2 环境说明](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/3.Remote_Tool_Installation_Connection.html) · [采集脚本](examples/puppypi_hardware_inventory.sh)

```sh
bash puppypi_hardware_inventory.sh > puppypi-hardware-inventory.txt
```

在已启动的开发工作台采集模拟器的原生 Humble 接口，然后离线对比两个文件。

```sh
docker compose -f compose.yaml -f compose.dev.yaml exec -T learning bash -lc \
  'source /opt/ros/humble/setup.bash && bash examples/puppypi_hardware_inventory.sh --graph-only --hardware simulator' \
  > simulator-inventory.txt
uv run python -m examples.compare_ros_inventory simulator-inventory.txt puppypi-hardware-inventory.txt
```

默认按 `/puppypi` 对比模拟器、按 `/` 对比真机。可用 `--sim-namespace` 和 `--hardware-namespace` 选择其他命名空间。报告列出两边实际名称与类型，`same_type` 表示单一类型名称一致，`different_type` 表示需要核对并转换消息，`multiple_types` 表示同一名称出现了多个类型，`*_only` 表示本次发现中只在一边出现。可用 `--map topic:/scan=/lidar/scan` 显式比较改名后的接口，两端名称都相对各自所选命名空间。加 `--json` 可保存结构化报告。话题、服务或动作采集失败会阻止比较，厂商包缺失会标在报告中。旧脚本的记录标为 `legacy`。报告只核对发现的名称和类型，消息方向、字段、QoS 和真机表现仍需另行验证。

## ROS 仿真器工程路线图

在[工程路线图](docs/roadmap.md)查看 L0–L6 的工作清单、验收条件和代码入口。每项待办在代码里有同编号的 TODO。

容器测试会依 `validation/container.json` 执行前端构建、Python/rosbridge 契约套件和路线图校验，并把命令、代码版本、种子、stdout/stderr 与汇总写入 `runs/validation/`。

## 固定步进实验

实验使用版本化 JSON，按仿真 tick 注入 rosbridge 命令，产出完整输入/输出记录和指标。样例包含长走廊直行及带传感器故障的仓库路线：

```sh
uv run python -m sim.experiments experiments/corridor-straight.json --output runs
uv run python -m sim.experiments --verify-replay runs/corridor-straight-ideal.json
```

噪声、量程、束分辨率、遮挡、里程计误差、IMU 偏置、相机帧率/标定、时间戳偏移、观测延迟和断流可以按起止 tick 配置。记录可离线重放并逐包对比。课程清单由 `course_catalog()` 提供，并标注合成输入、内置演示、外接算法和已知限制。

原生 ROS 2 运行时可另用 rosbag2 记录同一组话题：

```sh
sh examples/record_rosbag2.sh runs/native-baseline
```

## 可选 PyBullet 四足模型

默认模拟器继续使用轻量、可重复的平面底盘模型。PyBullet 是独立的可选刚体物理后端，包含四足 URDF、`FourLegRuntime` 速度到步态/关节反馈闭环、接触状态、地面射线和坡道/台阶场景：

```sh
docker compose --profile physics run --build --rm physics-test
```

报告写到 `runs/physics-validation/`。测试包含关节反馈、碰撞接触、雷达、IMU、超声波和 RGB 图像。`metrics.json` 记录射线测得的台阶与坡面高度，以及站立、前进、后退、左右转向和停车各 10 秒的实测结果。测试按位移、速度、倾斜和足端接触时间占比判定通过或失败。最新平地基准和待校准项目见 [路线图 L4-02](docs/roadmap.md#l4-机器人模型与硬件)。

已有物理镜像时，可以挂载当前的 Python、URDF 和测试文件，直接运行回归。

```sh
docker compose -f compose.yaml -f compose.dev.yaml run --rm --no-deps --pull never physics-test
```

通过 `PyBulletBackend(with_arm=True, with_bumper=True)` 可启用两种附件，也可以单独启用。调用 `arm_target(x, y, z)` 将以 `base_link` 为原点的目标坐标（米）转换为关节角，再传给 `step()`。用 `set_gripper_opening()` 设置夹爪间距（米），两指接触同一个动态物体后可抓取，张开后释放。前置碰撞条的接触状态通过 `PyBulletDeviceSuite.sample()` 返回的 `/touch` 读取。附件和传感器误差配置属于独立 PyBullet 实验，工作台默认使用平面底盘。

可在本机通过 `uv sync --extra physics` 安装。macOS/ARM 使用锁定的源码包，Docker 的 physics 目标预装 C/C++ 编译工具。连杆尺寸、惯量、接触参数和步态仍待真机校准。

## 原生 ROS 2 纯仿真联调

该路径会在同一个 ROS 2 Humble 容器中启动 WebSocket 适配器、ROS 2 CLI、smoke test 和真正的 SLAM Toolbox 算法节点；底盘与传感器仍全部来自模拟器，不需要连接 PuppyPi 真机：

```sh
docker compose --profile ros2 up --build --abort-on-container-exit --exit-code-from ros2-test ros2-test
```

测试检查仿真时钟、扫描、里程计、IMU、关节状态、相机和晚加入订阅者的静态 TF。它发送速度指令检查模拟里程计变化，再确认 SLAM Toolbox 发布了有观测数据的地图和 `map→odom`，并检查地图和定位是否回到网页使用的 WebSocket。通过时会生成 `runs/ros2-smoke.json`。测试记录在 `runs/ros2-validation/`，适配器和算法日志分别写入 `runs/ros2-adapter.log`、`runs/slam-toolbox.log`。

### SLAM 回环对照

在独立的仿真实例里跑两次同一条仓库闭合路线。两次都使用带漂移的里程计与带噪声的雷达，SLAM Toolbox 参数仅切换 `do_loop_closing`。路线控制器使用仿真真值跟踪航点，算法节点使用雷达和里程计。

```sh
docker compose -p three-robot-slam-loop --profile ros2 up --build --abort-on-container-exit --exit-code-from ros2-loop-test ros2-loop-test
```

用例从原生 `graph_visualization` 中查找连接起步扫描与返程扫描的约束。两组都抑制普通近邻链连接，验收要求只有开启回环的一组出现这类约束。两组的地图、实际轨迹、位姿图、回访偏差和配置文件保存在 `runs/slam-loop/`，对照结论在 `runs/slam-loop/comparison.json`。

### 已有地图定位与 Nav2

在独立的 Compose 项目中启动 Nav2 Humble 验收。它从仓库场景导出 PGM 和地图 YAML，加载同一场景，再启动 `map_server`、AMCL 和 Nav2。

```sh
docker compose -p three-robot-nav2 --profile nav2 up --build --abort-on-container-exit --exit-code-from nav2-test nav2-test
```

用例向 AMCL 发送初始位姿，检查定位结果和全局代价地图的膨胀，调用规划动作，然后验证一次到点和一次有反馈的中途取消。它还单独调用 `Wait` 检查行为服务。地图和报告写入 `runs/nav2-warehouse/` 和 `runs/nav2-validation/`。通过时生成 `runs/nav2-smoke.json`。

走廊恢复用例在机器人开始前进后加入路障。它检查雷达观测是否进入全局代价地图，以及原导航目标的 `number_of_recoveries` 是否增加。测试随后撤走障碍，等待原目标完成。地图和报告写入 `runs/nav2-corridor/` 和 `runs/nav2-recovery-validation/`。通过时生成 `runs/nav2-recovery-smoke.json`。

```sh
docker compose -p three-robot-nav2-recovery --profile nav2 up --build --abort-on-container-exit --exit-code-from nav2-recovery-test nav2-recovery-test
```

在 ROS 2 Humble 桌面用 RViz 手动验收时，先启动可访问的模拟器。各终端从项目根目录加载[上面的 ROS 和 Python 环境](#接入原生-ros-2)。在第一个终端加载仓库场景并启动无命名空间的适配器。如果模拟器在另一台主机，替换下面的 `127.0.0.1:9090`。

```sh
python -m examples.nav2_prepare validation/nav2-warehouse.json \
  --output runs/nav2-warehouse --bridge-url ws://127.0.0.1:9090
python -m examples.ros2_adapter --url ws://127.0.0.1:9090
```

在第二个终端启动 Nav2，在第三个终端启动 RViz。

```sh
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" ros2 launch examples/nav2_sim.launch.py \
  map:="$PWD/runs/nav2-warehouse/map.yaml"
```

```sh
rviz2 -d examples/puppypi-nav2.rviz --ros-args -p use_sim_time:=true
```

在 RViz 用 `2D Pose Estimate` 将 AMCL 初始化在仓库起点 `(-3.0, -0.8)`，朝向正 X。确认地图、激光和 TF 后，用 `2D Goal Pose` 在约 `(-1.5, -0.8)` 设目标，观察全局代价地图、路径和机器人位姿。

### RViz 容器验收

```sh
docker compose run --build --rm rviz-test
```

用例在容器的虚拟显示上启动原生 RViz2，并使用独立的模拟器。它检查两套预设的 ROS 订阅，使用 RViz 工具点选 AMCL 初始位姿和导航目标，并等待 Nav2 完成目标。结果、截图和节点日志写入 `runs/rviz-validation/`。

## Python 与 Rust 实现约定

Python API 也支持共享场景的多机实验，`FleetRuntime.reset(scenario, (RobotSpawn("alpha", Planar(...)), ...))` 建立实例。2–16 台机器人使用各自的 ROS 命名空间和控制 owner；每台机器人都能在激光扫描中看到其他机器人，碰撞用矩形 footprint 近似。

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

`/sim/mapping_source` 的 `source` 可选 `scan_match`、`ground_truth`、`slam_toolbox` 或 `amcl`；外部定位结果由 ROS 适配器经 `/sim/localization` 送回。`/sim/map_io` 通过 `action: "export"` 读取当前 OccupancyGrid，或用 `action: "import"` 和 `grid` 字段加载 JSON 格式的 ROS OccupancyGrid。导入网格需与模拟器的分辨率和 odom 原点一致。

订阅 `/sim/diagnostics` 可查看最近步进耗时、传感器话题帧率、连接数、待发队列和慢客户端丢帧统计。

用固定的多订阅端 profile 记录一段负载：

```sh
uv run python examples/load_simulator.py --clients 8 --seconds 20 --output runs/load-profile.json
```

```sh
docker compose run --build --rm test
docker compose down
```

测试容器运行前端构建、Python 测试、连入容器网络内模拟器的 WebSocket 契约测试以及路线图检查。宿主机上也可分别运行 `uv run python -m unittest discover -s tests -v` 和 `pnpm build`；WebSocket 契约测试需要 `PUPPYPI_BRIDGE_URL` 指向一个已启动的模拟器。Rust 版可复用相同的 WebSocket 测试。

仿真器实现平面运动约束，3D 步态用于可视化。舵机、四足接触和复杂地形可单独接入更细的物理仿真。Hiwonder 的 ROS 2 课程提供了 Gazebo 和 PuppyPi URDF 模型的说明。[PuppyPi ROS 2 仿真课程](https://docs.hiwonder.com/projects/PuppyPi/en/latest/docs/22.ROS2_Simulation_Course.html)
