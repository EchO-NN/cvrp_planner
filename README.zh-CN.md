# CVRP Planner｜多机器人仓库任务规划

[English](README.md) · 简体中文

在浏览器的仓库地图上摆放机器人和任务点，为每台车设置运力，为每个任务设置需求和停留时间。工作台用 OR-Tools 分配任务，用 Nav2 计算路径，再让 Nova Carter 在 NVIDIA Isaac Sim 的官方 Full Warehouse 场景中实际行驶。

[![仓库实录节选：车队出发、robot_2 驶入 T14 并停稳等待、白底地图上的任务进度](docs/media/warehouse-preview.gif)](https://cdn.jsdelivr.net/gh/EchO-NN/cvrp_planner@5d31b062a980b122e501caa65d4abdae138dbce8/docs/media/warehouse-demo.mp4)

**5 台机器人在 76.13 秒仿真时间内完成了 18 个任务。** 完整视频按原速同步回放。左上是仓库全景，右上是实时地图，下方轮换五台车的跟随镜头。看 **00:21**，右下的 `robot_2` 在 T14 等待，实测车速为 0.00 m/s，左下的 `robot_1` 正以 0.85 m/s 驶向 T18。[观看完整回放（76 秒，MP4）](https://cdn.jsdelivr.net/gh/EchO-NN/cvrp_planner@5d31b062a980b122e501caa65d4abdae138dbce8/docs/media/warehouse-demo.mp4) · [下载视频](https://raw.githubusercontent.com/EchO-NN/cvrp_planner/main/docs/media/warehouse-demo.mp4)

## 快速开始

在 Linux 上使用 Python 3.10，从仓库根目录启动工作台。只编辑地图、保存配置和计算任务分配时，安装以下 Python 依赖即可。

```bash
git clone https://github.com/EchO-NN/cvrp_planner.git
cd cvrp_planner
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m cvrp_planner.web
```

首次打开工作台时默认显示英文。在右上角的语言菜单中选择「简体中文」即可切换，浏览器会记住你的选择。切换时会保留当前任务和已计算的路线。新仿真的实时地图和录像使用启动仿真时选定的语言。[打开工作台](http://127.0.0.1:8765/) · [直接用中文打开](http://127.0.0.1:8765/?lang=zh-CN)

默认示例有 **4 台机器人、6 个任务点**，每个任务停留 3 秒。启动时加 `--config /path/to/mission.yaml` 可打开导出的任务集，加 `--port 8766` 可更换端口。

![工作台中的机器人起点、任务编号、静态 Nav2 路线和各车任务分配](docs/workbench.png)

### 从地图选点到视频回放

1. **摆放机器人和任务。** 点「放机器人」，在地图上选起点，填写名称和运载容量。点「放任务点」，在地图上选位置，填写需求和停留秒数。点击已有标记可编辑、移动或移除，也可以直接输入米制坐标。每次可规划 1–32 台车和 1–128 个任务。停留时间支持小数，填 0 表示无需等待。
2. **保存几套预设。** 点「新建配置」可以复制当前设置，或保留车队、从空任务集开始。用下拉框切换任务集，点「覆盖保存」更新选中的预设。起点、运力、任务和规划设置都会按地图保存。要分享给另一台电脑，可以在计算后从「导出方案」下载 YAML。
3. **计算并检查路线。** 点「计算路线」，查看各车的访问顺序、载荷、预计用时和停留时间。装好 Nav2 后，地图会画出从起点到最后一个任务的静态路径。点击某台车的分配卡可单独高亮，修改任务后需重新计算。导出 JSON 可得到访问顺序和逐段的米制 Nav2 路径。
4. **运行并回放。** 点「运行仿真」，工作台按标注坐标在官方仓库放置车队。主地图随仿真切换为实时状态，虚线是到当前目标的 Nav2 路径，实线是实际走过的轨迹。三维场景以彩色光标标出目标点，可切换高位斜俯视的仓库全景和能看到车身的跟随视角。运行结束后主地图恢复静态规划图，「下载本次视频」提供仓库全景、地图和每台车各自的 30 fps MP4。

## 运行 Nav2 和 Isaac Sim

| 要使用的功能 | 需要准备 |
| --- | --- |
| 地图编辑、预设、任务分配、YAML/JSON 导出 | 上述 Python 环境 |
| 静态路径预览 | ROS 2 Humble 的 Nav2，包括 `nav2_map_server`、`nav2_planner` 和 `nav2_navfn_planner` |
| 网页启动三维仿真与录像 | Nav2、可运行的 Isaac Sim 5.1，以及带 `libx264` 的 FFmpeg。首次加载需能访问 NVIDIA 官方资产库 |

工作台优先使用本机 Humble 的 Nav2，也支持本机已有的 Docker 镜像。默认镜像名为 `isaac_ros_dev-x86_64:latest`。其他已装好上述 Nav2 包的 Humble 镜像可通过 `CVRP_NAV2_IMAGE` 指定。Isaac Sim 安装在自定义位置时，在启动工作台前设置下面的路径。自定义占据地图需与三维仓库共用世界坐标系。[NVIDIA 官方仓库资产](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/assets/usd_assets_environments.html#warehouse) · [查看实录中的仓库全景](docs/warehouse.jpg)

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim   # 包含 python.sh 的目录
python -m cvrp_planner.web
```

预设保存在 `~/.ros/cvrp_planner/presets.sqlite3`。每次仿真的各路录像、USD 场景和日志保存在独立的 `~/.ros/cvrp_planner/scenes/scene-*` 目录。设置 `ROS_HOME` 可以更改根目录。

## 分配代价与到点等待

每台车从自己的起点出发，在最后一个任务点结束。每个任务恰好由一台车访问，该车承担的总需求不能超过其运力。规划器在膨胀的占据栅格上估算行驶距离，避开障碍物和未知区域。可以在「规划设置」中调整障碍物膨胀核和 OR-Tools 的求解时限。

```text
单车预计用时 = 行驶距离 ÷ 0.85 m/s + 该车所有任务的停留时间
车队代价     = 10000 × 最晚完工时间 + 各车预计用时之和
```

这使求解器优先缩短最后一台车的完工时间。估算用于比较分配方案，实际用时还包含转弯和制动。仿真中，每台车根据实测位姿向 Nav2 请求当前目标的路径，由 Isaac 的差速轮控制器跟踪。车驶入任务点 0.15 m 范围并停稳后才开始计时。等待期间其他车继续行驶。若车辆被推离或重新运动，该点的等待会重新计时。手动暂停会冻结仿真时钟，最后一个任务也需停满才计为完成。旧任务文件缺少停留时间时按 0 秒读取。

## 接入已有 ROS 2 车队

如需从 ROS 话题读取位姿，或通过各车的 `FollowWaypoints` 接口派发任务，将本仓库放在 Humble 工作区的 `src/cvrp_planner`。下面的构建命令在工作区根目录运行，数值依赖安装到 ROS 节点所用的系统 Python。

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup python3-opencv python3-scipy python3-yaml
/usr/bin/python3 -m pip install --user 'numpy>=1.23.5,<2' 'ortools==9.10.4067'
colcon build --packages-select cvrp_planner
source install/setup.bash
```

使用配套示例场景时，在仓库根目录执行以下命令。

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim
bash scripts/isaac/run_full_warehouse_nav_scene.sh --headless
bash scripts/isaac/open_stage_with_ros.sh scripts/isaac/generated/full_warehouse_nav_robots.example.usd
```

另开已加载 ROS 工作区的终端，两端使用相同的 `ROS_DOMAIN_ID`，然后启动 Nav2 和工作台。

```bash
ros2 launch cvrp_planner isaac_closed_loop.launch.py web_port:=8766 use_rviz:=false
```

在「机器人」页可读取实时位姿或选用手动起点。点击「提交给 Nav2」后，节点重新获取起点、求解并发布 `/cvrp_solution`。独立 ROS 车队中的每台车都需要对应的实体和已启动的 Nav2。通过 ROS 派发时，有停留要求的任务使用标注坐标，在航点成功后按 ROS 时钟等待。停留为 0 的任务沿用最多提前 1 m 的取货接近点。[默认机器人、话题及任务参数](cvrp_planner/params/params.yaml) · [Isaac 场景脚本说明](scripts/isaac/README.zh-CN.md)

只使用 ROS 规划和 XML 导出时，在任务文件中把 `cvrp_planner_node.ros__parameters.auto_dispatch` 设为 `false`，再运行以下命令。

```bash
ros2 launch cvrp_planner cvrp_planner.launch.py planner_params:=/absolute/path/to/mission.yaml
```

每次启动会打印独立的任务目录，保存参数、总 XML、按车拆分的 XML 和预览 PNG。原项目的 `params_generator`、`cvrp_node` 和 `xml_splitter` 入口仍可使用。

## 测试

在 Python 环境中运行规划测试，或在已构建的 ROS 2 工作区运行整套测试。

```bash
python -m pip install pytest
python -m pytest -q test/test_planning.py

# 已加载 ROS 工作区的终端
colcon test --packages-select cvrp_planner
colcon test-result --verbose
```

测试覆盖容量与可达性、地图坐标转换、任务停留代价、预设存取、静态路径、仿真控制和 ROS 航点结果处理。仓库使用 [MIT 许可证](LICENSE)。
