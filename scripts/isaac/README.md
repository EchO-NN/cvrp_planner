# Isaac Sim warehouse scene

English · [Simplified Chinese](README.zh-CN.md)

Run the commands below from the repository root. The example places four Nova Carter robots in NVIDIA’s Full Warehouse, each with its own ROS namespace. On first use, Isaac Sim loads the warehouse, robots, and materials from NVIDIA’s asset server.

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim
bash scripts/isaac/run_full_warehouse_nav_scene.sh --headless
bash scripts/isaac/open_stage_with_ros.sh scripts/isaac/generated/full_warehouse_nav_robots.example.usd
```

To run without a display, append `--headless` after the scene path in the second command. Use `open_stage_clean.sh` to inspect a scene without starting the ROS bridge. On a desktop, `launch_full_warehouse_nav_ros.sh` builds and opens the scene in one step. Pass `--no-rebuild` to reuse an existing USD file.

| File | Purpose |
| --- | --- |
| `full_warehouse_nav_robots.example.json` | Sets robot spawn positions, headings, capacities, and sensors. |
| `build_full_warehouse_nav_scene.py` | Writes the USD scene, a manifest, and a planner parameter template to `generated/` by default. |
| `open_warehouse_scene.py` | Opens the scene, attaches odometry and velocity control graphs, and starts the physics simulation. |
| `run_export_scene_occupancy_map.sh` | Exports a native occupancy map. The bundled mission uses the calibrated map included in the repository. |
| `run_isaac.sh` | Runs Isaac Sim’s standalone Python interpreter. Its `--ros` option loads the bundled Humble bridge libraries. |

If the standalone Python installation reports a missing `typing_extensions` module, install it in the project-local directory.

```bash
python3 -m pip install --target scripts/isaac/generated/.python typing_extensions
```

For the ROS workspace build, browser workflow, and Nav2 launch commands, see the [project README](../../README.md).
