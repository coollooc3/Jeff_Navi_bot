# Gazebo 工位巡检

[English quick start](../README.md) · [中文总览](../README.zh-CN.md) · [系统架构图](architecture.html)

## 从关机开始运行实时巡检

实时巡检用 **VMware 里的 Ubuntu 桌面、两个终端和 Ubuntu 浏览器**。小车、实体相机和手机热点可以关着。已导出的回放 HTML 可以直接在 Windows 打开，用于查看之前的任务。

### 1. 打开 Ubuntu，确认源码已经放好

启动 Ubuntu 并进入桌面。在已经安装 ROS 2 Humble 与 Gazebo 依赖的环境中，将本仓库克隆到独立工作空间。

```bash
mkdir -p ~/jeff_inspection_ws/src
cd ~/jeff_inspection_ws/src
git clone https://github.com/coollooc3/Jeff_Navi_bot.git
```

如果已有源码，可跳过克隆。依赖与完整构建命令见[英文快速开始](../README.md#reproduce-a-patrol)。

### 2. 终端 A，首次构建两个 ROS 包

```bash
cd ~/jeff_inspection_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select leap_nav_demo leap_patrol --symlink-install
```

等到出现 `Summary: 2 packages finished`。平时重启虚拟机后可以跳过构建。换用新版源码或修改了 launch 文件时，重新执行本步。

### 3. 终端 A，生成巡检场景并启动 Gazebo 和 Nav2

在同一个终端运行下面的命令。前两行在每个新终端都要重新执行，两个终端使用相同的 ROS 域。

```bash
source /opt/ros/humble/setup.bash
source ~/jeff_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1
cd ~/jeff_inspection_ws/src/Jeff_Navi_bot/leap_inspection

python3 patrol_scene.py "$HOME/leap_nav_data/inspection/assets" &&
ros2 run leap_nav_demo run_manual \
  --world "$HOME/leap_nav_data/inspection/assets/inspection.world" \
  --robot-sdf "$HOME/leap_nav_data/inspection/assets/burger_camera.sdf"
```

生成场景成功时可能没有输出。接着会看到 `SAVED:` 和日志目录，继续等到 **`READY:`**。保持终端 A 运行。默认在后台运行 Gazebo 仿真，需要观察 Gazebo 窗口时，在 `run_manual` 后加 `--gui`。

### 4. 终端 B，启动实时网页服务

在 Ubuntu 按 `Ctrl+Alt+T` 打开另一个终端。

```bash
source /opt/ros/humble/setup.bash
source ~/jeff_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1
cd ~/jeff_inspection_ws/src/Jeff_Navi_bot/leap_inspection

python3 console.py live "$HOME/leap_nav_data/inspection/console-runs"
```

看到 `Inspection console: http://127.0.0.1:8780/` 后，保持终端 B 运行。如果该行后还有 Python 异常，先在终端 B 处理异常。

### 5. Ubuntu 浏览器，开跑并查看结果

1. 在 **Ubuntu 里的浏览器**打开 [http://127.0.0.1:8780/](http://127.0.0.1:8780/)。这个地址指向当前系统，所以 Windows 浏览器中的同一个地址会找 Windows 上的服务。
2. 等页面右上角显示 **「仿真已就绪」**，确认地图和车载相机出现。第一次先保留默认任务 A → B → C 和默认牌面，点击 **「开始巡检」**。
3. 等页面显示 **「巡检完成」**，查看各站的结果和照片。每轮报告在 `~/leap_nav_data/inspection/console-runs/patrol-*/report.json`。
4. 要退出时，若任务仍在运行，先点 **「取消任务」**，等页面显示 **「已取消」**。再依次在终端 B、终端 A 按 `Ctrl+C`。

### 启动卡住时看哪里

| 看到的情况 | 检查 |
| --- | --- |
| `Package 'leap_nav_demo' not found`，或 `run_manual` 不认识 `--world`、`--robot-sdf` | 运行 `ros2 pkg prefix leap_nav_demo`，它应该指向本次工作空间的 `install/leap_nav_demo`。如果没有结果或指向旧工作空间，回到第 2 步构建，再加载这里的 `install/setup.bash`。 |
| 找不到 `cv2` 或 `cv2.aruco` | 在 Ubuntu 用 `python3 -c 'import cv2; print(cv2.__version__, hasattr(cv2, "aruco"))'` 检查，预期版本号后是 `True`。确实缺失时再联网安装 `python3-opencv`。 |
| 终端 A 超过约 90 秒还没有 `READY:` | 打开 `SAVED:` 后面目录的 `launch.log` 和 `observer.log`。如果提示已有 Gazebo 或 Nav2，先退出旧仿真。 |
| 浏览器显示连接失败 | 确认浏览器在 Ubuntu，并检查终端 B 是否仍在运行。端口被占用时，可改用 `python3 console.py --port 8781 live "$HOME/leap_nav_data/inspection/console-runs"`，然后在 Ubuntu 打开 `http://127.0.0.1:8781/`。 |
| 网页打开后一直显示「等待仿真」 | 先看终端 A 是否仍运行且已打印 `READY:`。若普通 TurtleBot3 场景启动成功也会打印 `READY:`，巡检仍需要第 3 步生成的世界和带相机的 SDF。 |

## 网页操作和回放

控制台显示占据地图、工位顺序、车的实时位姿、车载相机和任务进度。在地图或左侧任务清单点选工位，可查看留存照片、预期编号与识别编号。按 Esc 关闭照片，或在实时仿真中点“返回实时相机”。开始、取消和现场布置使用同一套巡检逻辑。

在“编排任务”中勾选本轮要访问的工位，用上下箭头调整顺序，填写每站预期的 ArUco 编号。任务单随结果一起保存。左侧的“布置现场”可选择 A、B 或 C，翻到已配置的另一面，也可移走标牌或放回。每个工位从开始检查起锁定到本轮结束，其他尚未检查的工位仍可调整。报告保存开跑时的牌面、途中改动和现场照片。

跑通默认任务后，可以在车前往 A 时翻转 A 的牌面，并提前移走 B 的标牌，观察它在两站分别报告标记不符和未检出。

真实运行记录也可以在 Windows 上查看。回放导出需要 Python 和 PyYAML，并从同一次运行的报告、照片和地图读取数据。`--export-html` 可以生成一份直接用浏览器打开的单文件页面，里面可试编下一轮任务单。实时版执行通过网页提交的任务单。

```bash
python console.py replay path/to/report.json --map path/to/map.yaml --export-html replay.html
```

## 可选的命令行巡检

`patrol_scene.py` 从已安装的 TurtleBot3 模型和世界生成本轮资源，在车体前方挂载 RGB 相机，在 A、B、C 放置工位牌。工位的坐标、朝向和预期编号在 [`patrol_route.yaml`](patrol_route.yaml) 中。任务用固定地图和既有 RPP 配置。

如果要直接从终端巡检，先按第 3 步启动仿真并等到 `READY:`。在已按第 4 步加载 ROS 环境、进入源码目录的终端 B 运行下面的命令来代替网页服务。`--demo-swap-b` 在 Nav2 正前往 B 时自动把 B 的牌翻到 9 号。

```bash
python3 inspection_patrol.py output/patrol-01 --demo-swap-b
```

也可以省去 `--demo-swap-b`，在 B 开始检查前从另一个已设置相同 ROS 环境的终端手动发起换牌。`true` 请求反面牌，`false` 请求正面牌。服务回复只确认请求已提交，最终是否应用写入报告的 `swap_finished` 事件。

```bash
ros2 service call /inspection_patrol/swap_b std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /inspection_patrol/status --full-length
ros2 service call /inspection_patrol/cancel std_srvs/srv/Trigger '{}'
```

Nav2 返回 `SUCCEEDED` 后先等里程计在 0.25 秒内持续显示低于停车阈值的线速度和角速度，再收集图像。报告记录到站、停稳、取证的时间。当前仿真的 18 cm 工位牌需要在画面中达到最小尺寸才计入本工位结果。`visible_ids` 保留原始检测，`observed_ids` 是尺寸检查后的编号。结果写入运行目录的 `report.json` 和各工位子目录。修改路线后，场景生成器与任务程序应使用同一份 `--route` 配置。

## 固定相机验证

单工位原型把相机固定在小车停稳后的观察位置。B 工位有一块双面 ArUco 牌，正面是 `7`，反面是 `9`。`swap` 通过 Gazebo 的场景服务翻转牌子或把它移出视野。`observe` 从 `/inspection/camera/image_raw` 读取实际相机画面，用 OpenCV 读取编号。

```mermaid
flowchart LR
    Operator[操作员换牌] -->|SetEntityState| Scene[Gazebo 工位]
    Scene -->|RGB 图像| Camera[ROS 2 相机话题]
    Camera --> Detector[OpenCV ArUco]
    Detector --> Evidence[观测编号与图像]
```

### 在 Ubuntu 运行

使用 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。现有 Navi Bot 仿真环境应已有 `gazebo_ros`、`gazebo_plugins` 和 `gazebo_msgs`。Python 需要 NumPy 和带 ArUco 的 OpenCV。缺少相机插件或 ArUco 时可以安装 `ros-humble-gazebo-plugins` 和 `python3-opencv`。

两个终端均在本目录打开，设置同一组仿真环境变量。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=179 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://localhost:11359
```

在第一个终端生成世界文件并启动 Gazebo。窗口里可观察工位和牌子。

```bash
python3 scene.py /tmp/leap_inspection.world
ros2 launch gazebo_ros gazebo.launch.py world:=/tmp/leap_inspection.world
```

在第二个终端运行整套换牌验证，每次使用新的输出目录。

```bash
python3 inspect_station.py verify output/swap-01
```

`verify` 先让正面朝向相机，取三帧连续匹配的图像，再翻到背面，等待时间戳更新且三帧都识别到 `9`。通过后输出 `report.json` 和两组原始、带框 PNG。遇到相机无图、检测不稳定或换牌失败时，命令返回非零状态。

也可以在 Gazebo 正运行时单独换牌和观察。`empty` 会把牌移出视野。

```bash
python3 inspect_station.py swap 7
python3 inspect_station.py observe
python3 inspect_station.py swap 9
python3 inspect_station.py observe
```

`observe` 只报告连续三帧的观察编号。空列表表示这一小段画面里没有读到标记。可用 `observe --output output/observation-01` 为任意一次观察保存图像。工位巡检功能还需要结合任务单与完整观察窗口生成结果。

`inspect` 将命令启动时的 Gazebo `/clock` 作为一次受控的到站时间，等待采集时间戳严格晚于它的新图。三张独立新图读到同一组编号后生成报告和照片。窗口结束时，有新图但全程未检出会报告 `marker_not_detected`，没有合格新图会报告 `camera_no_data`。识别结果仍不稳定时命令返回错误。

```bash
python3 inspect_station.py swap 9
python3 inspect_station.py --timeout 5 inspect 7 output/arrival-01
```

这个场景用固定相机和受控到站时刻验证采图规则。接入导航时由 Nav2 到站回调提供到站时刻。

## 工位结果练习

任务单始终要求 B 工位出现 `7` 号牌。上面的 `verify` 命令会保存换牌前后的两份相机观测。`station_result.py` 中的 `classify_marker()` 接收预期的一个整数和相机读出的编号列表，返回状态字符串。`None` 表示观察窗口没有收到新图像，`[]` 表示收到图像但未检出编号。

用已经保存的仿真记录检查工位结果。只需 Python，也可以在 Windows 上运行。

```bash
python check_station_result.py output/swap-01/report.json
```

检查脚本覆盖无图、未检出和同时读到多个编号，再读取真实 Gazebo 记录，检查 `[7]` 和 `[9]` 对同一张任务单的结果。在准备好的证据报告上，换牌前应为 `marker_ok`，换牌后应为 `marker_mismatch`。

`leap_patrol` 的 `PatrolClient` 可接收 `inspect_arrival` 回调。Nav2 到站成功后，它等待回调提供的 Future 完成，记录工位结果，再按路线推进。检查期间取消会使该 Future 的迟到结果失效。该回调已接入巡检控制台，Gazebo 已有真实 Nav2 到站后采图、保存照片并继续巡检的运行记录。

## 在 VS Code 中读代码

- `scene.py` 定义相机、工位和牌子的几何，并生成世界文件。
- `inspect_station.py` 接相机和场景服务，提供手动操作与带证据的验证。
- `vision.py` 封装 ArUco 图案生成与检测。
- `check_scene.py` 从 SDF 几何还原两面的图案并解码，可用 `python3 check_scene.py` 离线检查方向。真实相机画面由 Gazebo 运行时取得。

相关接口来自 [Gazebo ROS 相机插件](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_camera.cpp) 和 [Gazebo ROS 场景服务](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_ros/src/gazebo_ros_state.cpp)。
