# CVRP Planner

English · [Simplified Chinese](README.zh-CN.md)

Place robots and tasks on a warehouse map, set each robot’s carrying capacity, and choose how long it must stop at each task. CVRP Planner uses OR-Tools to assign the work, Nav2 to plan paths, and NVIDIA Isaac Sim to run the fleet in the official Full Warehouse scene.

[![Warehouse simulation highlights showing the fleet setting off, robot_2 stopping at T14, and the live map as the last task finishes](docs/media/warehouse-preview-en.gif)][replay]

**Five Nova Carter robots completed 18 tasks in 76.13 seconds of simulation time.** At **00:21**, the lower-right camera shows `robot_2` waiting at T14 at 0.00 m/s. In the lower-left view, `robot_1` is still driving toward T18 at 0.85 m/s. The full replay runs at the original simulation speed, with the warehouse and live map above and two chase cameras cycling through the fleet below. [Watch the full replay (76 seconds)][replay] · [Download the MP4][download]

## Quick start

Use Python 3.10 on Linux. The Python dependencies below are sufficient to edit missions, save presets, and compute task assignments.

```bash
git clone https://github.com/EchO-NN/cvrp_planner.git
cd cvrp_planner
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m cvrp_planner.web
```

The workbench opens in English on your first visit. Use the language menu in the top bar to switch between English and Simplified Chinese. The workbench remembers your choice in this browser and keeps your current mission and calculated routes when you switch. New simulations use the language selected at launch for the live map and recordings. [Open the workbench](http://127.0.0.1:8765/)

The bundled example starts with **four robots and six tasks**, each with a three-second stop. To load an exported mission, start the server with `--config /path/to/mission.yaml`. To use another port, add `--port 8766`.

![Workbench showing robot starts, numbered tasks, static Nav2 paths, and the assignment for each robot](docs/workbench-en.png)

### Plan and run a mission

1. **Place the fleet and tasks.** Select **Place robot**, click a starting position, and enter the robot’s name and carrying capacity. With **Place task**, choose a location, demand, and dwell time in seconds. Click an existing marker to edit, move, or remove it. You can also enter coordinates in meters. A mission supports 1–32 robots and 1–128 tasks. Dwell times can be fractional. Set a task to zero if the robot can pass through.
2. **Save a preset.** **New configuration** lets you copy the current mission or keep the fleet and start with an empty task list. Use the dropdown to switch between presets for the current map. **Overwrite** updates the selected preset, including its starts, capacities, tasks, and planning settings. To share a mission, calculate it and choose **Export plan** to download the YAML file.
3. **Inspect the plan.** Select **Calculate routes** to see each robot’s task order, load, estimated completion time, and time spent at stops. With Nav2 installed, the map shows the static path from each robot’s start through all its assigned tasks. Click a robot’s assignment card to highlight its path. Recalculate after editing. The JSON export includes task order and, when available, the Nav2 path for each leg in meters.
4. **Run and replay.** Select **Run simulation** to spawn the robots at their marked coordinates. The map switches to live tracking. Dashed lines show the current Nav2 paths and solid lines trace where the robots have driven. In the 3D view, colored markers identify the goals. Switch between the elevated warehouse overview and a chase camera behind each robot. When the run ends, the workbench returns to the static plan. **Download videos** offers a synchronized 30 fps MP4 for the overview, the map, and each robot.

## Nav2 and Isaac Sim setup

| Feature | Requirements |
| --- | --- |
| Map editing, presets, task assignment, YAML and JSON export | The Python environment from the quick start |
| Static path previews | Nav2 for ROS 2 Humble, including `nav2_map_server`, `nav2_planner`, and `nav2_navfn_planner` |
| 3D simulation and video recording from the workbench | Nav2, a working Isaac Sim 5.1 installation, and FFmpeg with `libx264`. The first run needs access to NVIDIA’s asset server. |

The workbench looks for a local Humble installation first. It can also start Nav2 from a local Docker image. The default image name is `isaac_ros_dev-x86_64:latest`. Set `CVRP_NAV2_IMAGE` to use another Humble image with the required Nav2 packages.

If Isaac Sim is installed in a custom location, set `ISAAC_SIM_ROOT` to the directory containing `python.sh` before starting the workbench. A custom occupancy map must use the same world coordinates as the warehouse. [NVIDIA warehouse assets](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/assets/usd_assets_environments.html#warehouse) · [Warehouse overview from the recording](docs/warehouse-en.jpg)

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim
python -m cvrp_planner.web
```

Presets are stored in `~/.ros/cvrp_planner/presets.sqlite3`. Each simulation gets a separate `~/.ros/cvrp_planner/scenes/scene-*` directory for its recordings, USD scene, and logs. Set `ROS_HOME` to change the root directory.

## Route cost and dwell time

Each robot starts at its own marked position and finishes at its last task. The solver assigns each task to exactly one robot and keeps that robot’s total demand within its carrying capacity. It estimates travel distance on an inflated occupancy grid, treating obstacles and unknown cells as impassable. Open **Planning settings** to adjust obstacle inflation and the solver’s time limit.

```text
Estimated route time = travel distance / 0.85 m/s + total dwell time on the route
Fleet cost           = 10,000 × longest estimated route time + sum of estimated route times
```

The large weight favors plans that finish the last robot’s work earlier. Actual completion times also depend on turns and braking. During a run, each robot sends its measured pose and current goal to Nav2, then tracks the returned path with Isaac Sim’s differential-drive controller.

A timed stop begins when the robot is within 0.15 m of the task and has come to rest. Other robots keep moving. If the robot moves again or leaves the goal area, its dwell timer restarts. Pausing the simulation freezes its clock and all dwell timers. The final task also requires its full stop. Older mission files that omit dwell time use zero seconds.

## Connect an existing ROS 2 fleet

To read poses from ROS topics and dispatch tasks through each robot’s `FollowWaypoints` action, place this repository at `src/cvrp_planner` in a ROS 2 Humble workspace. Run the following commands from the workspace root. Install the numerical dependencies into the system Python used by ROS.

```bash
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup python3-opencv python3-scipy python3-yaml
/usr/bin/python3 -m pip install --user 'numpy>=1.23.5,<2' 'ortools==9.10.4067'
colcon build --packages-select cvrp_planner
source install/setup.bash
```

To use the bundled scene, run these commands from the **repository root**.

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim
bash scripts/isaac/run_full_warehouse_nav_scene.sh --headless
bash scripts/isaac/open_stage_with_ros.sh scripts/isaac/generated/full_warehouse_nav_robots.example.usd
```

In a second terminal, source the same ROS workspace, use the same `ROS_DOMAIN_ID`, and launch Nav2 and the workbench.

```bash
ros2 launch cvrp_planner isaac_closed_loop.launch.py web_port:=8766 use_rviz:=false
```

In the **Robots** tab, choose live poses or manually marked starts. **Submit to Nav2** refreshes the starts, solves the mission, and publishes `/cvrp_solution`. Each robot in an independently launched fleet needs a corresponding robot entity and a running Nav2 stack. For a timed task, the ROS dispatcher sends the marked coordinates and waits on the ROS clock after the waypoint succeeds. For a zero-dwell task, it may use a pickup approach point up to 1 m before the marker. [Default robot, topic, and task parameters](cvrp_planner/params/params.yaml) · [Isaac Sim scene scripts](scripts/isaac/README.md)

For ROS planning and XML export only, set `cvrp_planner_node.ros__parameters.auto_dispatch` to `false` in the mission file, then run the planner.

```bash
ros2 launch cvrp_planner cvrp_planner.launch.py planner_params:=/absolute/path/to/mission.yaml
```

The launch prints the mission directory where it saves the parameters, the combined XML, per-robot XML files, and a PNG preview. The original `params_generator`, `cvrp_node`, and `xml_splitter` entry points remain available.

## Tests

Run the planner tests in the Python environment. To run the full suite, use a terminal with the built ROS 2 workspace sourced.

```bash
python -m pip install pytest
python -m pytest -q test/test_planning.py

# In the ROS 2 workspace
colcon test --packages-select cvrp_planner
colcon test-result --verbose
```

The suite covers capacity and reachability, map coordinate transforms, dwell-time costs, presets, static paths, simulation controls, and ROS waypoint results. [MIT license](LICENSE)

[replay]: https://cdn.jsdelivr.net/gh/EchO-NN/cvrp_planner@8b7cb996fa6cba6d4a257aa8713ab54240abe85c/docs/media/warehouse-demo-en.mp4
[download]: https://raw.githubusercontent.com/EchO-NN/cvrp_planner/main/docs/media/warehouse-demo-en.mp4
