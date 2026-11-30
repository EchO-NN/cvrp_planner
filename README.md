# CVRP Planner

在仓库占据地图上给多台机器人分配取货任务。可以直接在浏览器中试算，也可以通过 ROS 2 把航点交给 Isaac Sim 中的 Nova Carter 和 Nav2。

![默认仓库的任务点、机器人路线与车队分配](docs/workbench.png)

## 打开网页

在仓库根目录执行以下命令。已验证的离线环境为 Linux、Python 3.10 和 Chrome。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m cvrp_planner.web
```

打开 [本地规划工作台](http://127.0.0.1:8765)。首次打开会用随包地图、4 台车和 6 个任务点试算。服务只监听本机，前端资源随包提供。用 `--port 8766` 可更换端口，用 `--config /path/to/mission.yaml` 可加载其他场景。

- 点击「放任务点」，在地图上选位置、填写需求后保存，可连续布置多个任务。要移动已有任务，先点「查看」，再点地图上的任务编号（也可直接点右侧的任务行），选「地图选点」并点新位置。需求量会保留，点「保存」生效。
- 点击「放机器人」，再点击地图的可通行位置，确认名称和容量后保存。也可以在「机器人」标签点击「+」按 X、Y 坐标新增。每次可用 1 至 32 台车参与规划。
- 要移动已有机器人，点它的地图标记或列表行，选择「地图选点」并在地图上点新起点，保存即可。在同一弹窗点击「移除机器人」可将它移出本次任务。编辑完成后点击「计算路线」。
- 在「规划设置」可调整 OR-Tools 的搜索时限和地图膨胀核尺寸。
- 点击车辆分配卡可以单独高亮该车路线。地图支持拖动、缩放和恢复视图。
- 「导出方案」可以下载带有米制路径、任务访问顺序和载荷的 JSON，或下载可再次加载的 ROS 参数 YAML。未导出的网页编辑只保存在当前页面。

## 在官方仓库里运行标注的车队

![两台按地图布置的 Nova Carter 位于 NVIDIA 官方仓库，地面显示其任务与路线](docs/warehouse.jpg)

在装有 Isaac Sim 5.1 的主机上打开工作台。点击「仿真场景」，工作台会加载 NVIDIA 官方 Full Warehouse，在地图标注的世界 X、Y 坐标各生成一台 Nova Carter。环境使用官方 USD 中的货架、叉车、地面和碰撞体。车辆初始朝向取路线第一段的方向，待命车辆朝世界坐标的 +X。自定义占据地图需要和这个仓库使用同一个世界坐标系。[NVIDIA 仓库资产目录](https://docs.isaacsim.omniverse.nvidia.com/latest/assets/usd_assets_environments.html#warehouses)

1. 在初始暂停画面核对机器人数量、名称和实测位置。没有任务时也可以生成场景并切换视角。
2. 点击「开始运行」，机器人通过差速轮控制跟踪规划折线。网页显示 Isaac 相机画面、物理仿真时间、各车的实际坐标和到达的任务数。可以暂停，在「仓库全景」「仓内透视」和各车的跟随视角之间切换。此模式直接控制 Isaac 轮关节，可独立于 ROS 运行。
3. 关闭预览可返回地图编辑。用「按当前标注重建」将修改应用到新场景。「结束仿真」释放仿真进程，任务全部完成后也会自动释放。

「下载 USD 场景」保存带有初始机器人位姿、相机和路线的 USD，场景引用 NVIDIA 环境和机器人资产。每次运行的场景、日志及最后一帧保存在 `~/.ros/cvrp_planner/scenes/scene-*`，设置了 `ROS_HOME` 时使用对应目录。首次加载需要能够访问官方资产库。若工作台找不到本机的 Isaac Sim，可在启动它的终端先执行 `export ISAAC_SIM_ROOT=/path/to/isaac-sim`。

## 规划方式

每台机器人从自己的起点出发，在最后一个任务点结束。任务不可拆分，所有任务都要访问一次，单车总需求不得超过容量。OR-Tools 以最长单车里程为主要代价，同时计入车队总里程。限时搜索给出可行解，不保证全局最优。

地图使用 ROS YAML 的 `resolution`、`origin`（含旋转）、`negate` 和占据阈值。规划器在膨胀后的可通行区域寻找路线，禁止对角穿过障碍的夹角，只有整段可通行才会拉直折线。未知栅格视为不可通行。随包地图约为 0.0499 m/px，默认 31 像素椭圆核给障碍物留出约 0.75 m。Nav2 用半径 0.70 m 的圆形轮廓覆盖车体转向时占用的空间，通过 Regulated Pure Pursuit 跟踪路径，给车尾绕货架留下余量。车体尺寸参考 [NVIDIA 的 Carter 导航配置](https://github.com/isaac-sim/IsaacSim-ros_workspaces/blob/main/humble_ws/src/navigation/carter_navigation/params/carter_navigation_params.yaml)。

网页里程量到任务坐标。Nav2 延续项目的取货约定，在最后一段来路上使用最多提前 1 m 的接近点，并根据自己的代价地图进行局部导航。网页显示规划距离。实际行驶距离需用仿真里程计测量。

## ROS 2 Humble 与 Isaac Sim

在装有 Humble、Navigation2、Nav2 Bringup 和 colcon 的工作区中，将本仓库放入 `src/cvrp_planner`。用运行 ROS 节点的系统 Python 安装数值依赖。Ubuntu 22.04 的系统 OpenCV 使用 NumPy 1.x。

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup python3-opencv python3-scipy python3-yaml
/usr/bin/python3 -m pip install --user 'numpy>=1.23.5,<2' 'ortools==9.10.4067'
colcon build --packages-select cvrp_planner
source install/setup.bash
```

在仓库根目录启动仿真。将 `ISAAC_SIM_ROOT` 指向包含 `python.sh` 的 Isaac Sim 目录。首次生成和打开场景需要访问 NVIDIA 的官方仓库和机器人资产。

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim
bash scripts/isaac/run_full_warehouse_nav_scene.sh --headless
bash scripts/isaac/open_stage_with_ros.sh scripts/isaac/generated/full_warehouse_nav_robots.example.usd
```

另开一个已加载 ROS 工作区的终端，启动 Nav2 和网页。两端使用同一 `ROS_DOMAIN_ID`。已运行离线网页时可以指定另一个端口。

```bash
ros2 launch cvrp_planner isaac_closed_loop.launch.py web_port:=8766 use_rviz:=false
```

打开启动终端打印的网址。默认使用实时里程计，在缺少个别位姿时按 `pose_wait_timeout` 回退到配置起点。机器人标签的「读取实时位姿」会更新预览起点。点击「提交给 Nav2」后，ROS 规划节点重新获取起点、求解、发布 `/cvrp_solution`，并调用各车的 `FollowWaypoints`。执行状态、拒绝目标和遗漏航点都写入终端。

手动标注的机器人使用指定的地图坐标参与规划，其他车继续更新实时位姿。已配置的车可在编辑弹窗中点「使用实时位姿」并保存来切回。增减的是本次参与规划的车辆；在 Isaac 中运行时，新增车辆还需有相应的仿真实体和已启动的 Nav2。原有车辆沿用各自的话题、action 和里程计原点，新车默认使用其名称作为 ROS 命名空间。

仅运行 ROS 规划与 XML 导出时，将任务文件中的 `cvrp_planner_node.ros__parameters.auto_dispatch` 设为 `false`，然后执行：

```bash
ros2 launch cvrp_planner cvrp_planner.launch.py planner_params:=/absolute/path/to/mission.yaml
```

每次 launch 的参数、总 XML、按车拆分的 XML 和预览 PNG 都保存在启动时打印的独立目录（默认 `~/.ros/cvrp_planner/mission-*`）。ROS 的入口 `params_generator`、`cvrp_node`、`xml_splitter` 以及原有 XML 标签保持兼容。可在 [默认任务参数](cvrp_planner/params/params.yaml) 修改机器人、话题、action 名称、地图和起点。

## 验证

在 Isaac Sim 5.1 的仓库场景中，使用 ROS 2 Humble 和 Nav2 实测了默认任务。4 台 Nova Carter 分别完成了 2、2、1、1 个接近航点，Nav2 对全部 6 个航点均返回成功。默认起点对应的离线方案总长 72.81 m，最长单车路线为 23.01 m。

```bash
# 纯 Python 回归测试
python -m pip install pytest
python -m pytest -q test/test_planning.py

# 已加载 ROS 环境的工作区
colcon test --packages-select cvrp_planner
colcon test-result --verbose
```

回归用例覆盖默认任务全量分配、容量限制、绕障、互不连通的区域、重合任务点、未知栅格、地图原点旋转，以及修改参数后必须重新计算才可提交。ROS 用例还会检查执行被取消、中止或遗漏航点的状态。原仓库的版权头检查默认跳过。
