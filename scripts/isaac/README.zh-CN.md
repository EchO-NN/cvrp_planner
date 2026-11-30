# Isaac Sim 仓库场景

[English](README.md) · 简体中文

在仓库根目录运行。默认配置使用 NVIDIA 的 Full Warehouse、四台 Nova Carter，以及各自的 ROS 命名空间。首次运行会从官方资产服务器加载场景、机器人和材质。

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim
bash scripts/isaac/run_full_warehouse_nav_scene.sh --headless
bash scripts/isaac/open_stage_with_ros.sh scripts/isaac/generated/full_warehouse_nav_robots.example.usd
```

无显示器运行时，在第二条脚本的场景路径后加 `--headless`。只观察场景可以用 `open_stage_clean.sh`。桌面环境下也可以用 `launch_full_warehouse_nav_ros.sh` 生成并打开场景，已有 USD 时传入 `--no-rebuild`。

- `full_warehouse_nav_robots.example.json` 定义出生位置、朝向、容量和传感器。
- `build_full_warehouse_nav_scene.py` 生成 USD、清单和规划参数模板，默认输出到 `generated/`。
- `open_warehouse_scene.py` 打开场景，挂载里程计和速度控制图，再启动物理仿真。
- `run_export_scene_occupancy_map.sh` 单独导出原生占据地图。默认任务使用仓库随附的标定地图。
- `run_isaac.sh` 使用独立版解释器及内置 Humble bridge。精简安装若提示缺少 `typing_extensions`，可以单独补到项目目录：

```bash
python3 -m pip install --target scripts/isaac/generated/.python typing_extensions
```

ROS 工作区构建、网页操作与闭环启动步骤见[项目说明](../../README.zh-CN.md)。
