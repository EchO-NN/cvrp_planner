#!/usr/bin/env python3
"""Place the annotated fleet in NVIDIA Full Warehouse and drive its Carter wheels."""

import json
import math
from pathlib import Path
import sys
import time
import traceback


def write_json(path, value):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False))
    temp.replace(path)


def set_view(camera, target, offset, up):
    from pxr import Gf

    target = Gf.Vec3d(*target)
    matrix = Gf.Matrix4d().SetLookAt(target + Gf.Vec3d(*offset), target, Gf.Vec3d(*up))
    camera.MakeMatrixXform().Set(matrix.GetInverse())


def drive(robot, waypoints, cursor, action):
    import numpy as np

    pos, q = robot.get_world_pose()
    x, y = float(pos[0]), float(pos[1])
    while cursor < len(waypoints):
        tx, ty = waypoints[cursor]['xy']
        if math.hypot(tx - x, ty - y) > 0.10:
            break
        cursor += 1
    left = right = 0.0
    if cursor < len(waypoints):
        dx, dy = tx - x, ty - y
        w, a, b, c = map(float, q)
        yaw = math.atan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c))
        error = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        velocity = min(0.85, 1.5 * math.hypot(dx, dy)) * max(0.0, math.cos(error))
        if abs(error) > 0.4:
            velocity = 0.0
        angular = max(-1.1, min(1.1, 2.5 * error))
        left = (velocity - 0.2066 * angular) / 0.14
        right = (velocity + 0.2066 * angular) / 0.14
    robot.apply_wheel_actions(action(joint_velocities=np.array([left, right])))
    return cursor


def run(app, directory):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.robot.wheeled_robots.robots import WheeledRobot
    from isaacsim.storage.native import get_assets_root_path
    from PIL import Image
    from pxr import Gf, Sdf, UsdGeom

    spec = json.loads((directory / 'scene.json').read_text())

    def save_state(data):
        write_json(directory / 'state.json', data)

    save_state({'phase': 'building', 'message': '正在载入 NVIDIA Full Warehouse'})
    asset_root = get_assets_root_path()
    if not asset_root:
        raise RuntimeError('无法访问 NVIDIA Isaac 资产库')
    source = asset_root + spec['environment']
    source_layer = Sdf.Layer.FindOrOpen(source)
    if not source_layer:
        raise RuntimeError('无法加载 NVIDIA Full Warehouse：' + source)
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    stage.GetRootLayer().subLayerPaths.append(source)
    print('Warehouse USD:', source, flush=True)
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
    floor = spec['bounds']
    camera = UsdGeom.Camera.Define(stage, '/World/PlannerOverview')
    camera.CreateFocalLengthAttr(20)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 10000))
    center = np.mean(floor, axis=0)
    edges = [np.array(floor[i]) - floor[0] for i in (1, 3)]
    long, short = edges
    if np.linalg.norm(short) > np.linalg.norm(long):
        long, short = short, -long
    short_dir = short / np.linalg.norm(short)
    span = max(np.linalg.norm(long), np.linalg.norm(short) * 16 / 9) * 1.06

    def show_overview():
        # An orthographic camera inside the building sees the aisles under the official roof.
        camera.CreateProjectionAttr('orthographic')
        camera.CreateHorizontalApertureAttr(span * 10)
        camera.CreateVerticalApertureAttr(span * 10 * 9 / 16)
        set_view(camera, [*center, 0], (0, 0, 4.2), [*short_dir, 0])

    show_overview()
    palette = [(0.48, 0.85, 0.12), (0.04, 0.8, 0.68), (0.98, 0.46, 0.12),
               (0.55, 0.37, 0.9), (0.23, 0.56, 0.94), (0.9, 0.29, 0.56)]
    robots = []
    for i, r in enumerate(spec['robots']):
        save_state({'phase': 'building', 'message': '放置 ' + r['name']})
        shade = palette[i % len(palette)]
        yaw = r['yaw']
        robot = WheeledRobot(
            prim_path=f'/World/Robots/R{i}', name=f'carter_{i}', create_robot=True,
            usd_path=asset_root + '/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd',
            wheel_dof_names=['joint_wheel_left', 'joint_wheel_right'],
            position=np.array([*r['start'], 0.10]),
            orientation=np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
        stage.GetPrimAtPath(f'/World/Robots/R{i}').SetDisplayName(r['name'])
        robots.append(world.scene.add(robot))
        line = [r['start']] + [v['xy'] for v in r['waypoints']]
        if len(line) > 1:
            curve = UsdGeom.BasisCurves.Define(stage, f'/World/Routes/R{i}')
            curve.CreateTypeAttr('linear')
            curve.CreateCurveVertexCountsAttr([len(line)])
            curve.CreatePointsAttr([(*p, 0.018) for p in line])
            curve.CreateWidthsAttr([0.085])
            curve.SetWidthsInterpolation('constant')
            curve.CreateDisplayColorAttr([shade])
        for wp in r['waypoints']:
            if wp['task'] is not None:
                mark = UsdGeom.Cylinder.Define(stage, f"/World/Tasks/T{wp['task']}")
                mark.CreateRadiusAttr(0.29)
                mark.CreateHeightAttr(0.025)
                mark.AddTranslateOp().Set((*wp['xy'], 0.025))
                mark.CreateDisplayColorAttr([shade])

    stage.GetRootLayer().Export(str(directory / 'warehouse.usd'))
    product = rep.create.render_product(str(camera.GetPath()), (960, 540))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach(product)
    world.reset()
    for _ in range(12):
        world.step(render=False)
    cursors = [0] * len(robots)
    elapsed, frame = 0.0, 0
    previous_view = last_state = None
    progress = [(0, tuple(r['start']), 0.0) for r in spec['robots']]
    while app.is_running():
        control = json.loads((directory / 'control.json').read_text())
        running = control['play']
        view = control['view']
        initial = frame == 0
        if running:
            for _ in range(8):
                for i, (robot, r) in enumerate(zip(robots, spec['robots'])):
                    cursors[i] = drive(robot, r['waypoints'], cursors[i], ArticulationAction)
                world.step(render=False)
                elapsed += 1 / 60
        telemetry = []
        complete = True
        for i, (robot, r) in enumerate(zip(robots, spec['robots'])):
            p, _ = robot.get_world_pose()
            xy = [float(p[0]), float(p[1])]
            if not all(math.isfinite(v) for v in xy):
                raise RuntimeError(r['name'] + ' 返回了无效的物理位姿')
            if not math.isfinite(float(p[2])) or p[2] < -2:
                raise RuntimeError(r['name'] + ' 已离开仓库地面，请核对地图和起点')
            if cursors[i] < len(r['waypoints']):
                complete = False
                last_cursor, last_xy, last_time = progress[i]
                if last_cursor != cursors[i] or math.dist(last_xy, xy) > 0.16:
                    progress[i] = (cursors[i], xy, elapsed)
                elif elapsed - last_time > 22:
                    raise RuntimeError(r['name'] + ' 持续受阻，请调整起点或路线')
            telemetry.append({'name': r['name'], 'xy': xy, 'done': [
                wp['task'] for wp in r['waypoints'][:cursors[i]] if wp['task'] is not None
            ]})
        if running or initial or view != previous_view:
            if view is not None:
                camera.CreateProjectionAttr('perspective')
                camera.CreateHorizontalApertureAttr(32)
                camera.CreateVerticalApertureAttr(18)
                if view == 'aisle':
                    set_view(camera, (-6, 10.5, 0.5), (0, -26, 5.2), (0, 0, 1))
                else:
                    x, y = telemetry[view]['xy']
                    set_view(camera, (x, y, 0.35), (-0.52, -0.68, 3.15), (0, 1, 0))
            elif previous_view is not None:
                show_overview()
            rep.orchestrator.step(rt_subframes=8 if initial or view != previous_view else 2,
                                  delta_time=0.0, pause_timeline=False)
            pixels = rgb.get_data()
            if pixels is None or pixels.size == 0:
                raise RuntimeError('Isaac 相机没有输出画面')
            temp = directory / 'frame.tmp'
            Image.fromarray(np.asarray(pixels)[:, :, :3]).save(temp, 'JPEG', quality=86)
            temp.replace(directory / 'frame.jpg')
            frame += 1
            previous_view = view
        phase = 'completed' if complete and running else 'running' if running else 'paused'
        state = {'phase': phase, 'time': round(elapsed, 3), 'robots': telemetry, 'frame': frame}
        if state != last_state:
            save_state(state)
            last_state = state
        if phase == 'completed':
            break
        if not running:
            time.sleep(0.15)


def main():
    directory = Path(sys.argv[1]).resolve()
    app = None
    try:
        from isaacsim import SimulationApp

        app = SimulationApp({
            'headless': True, 'width': 960, 'height': 540, 'renderer': 'RayTracedLighting',
            'anti_aliasing': 2, 'multi_gpu': False,
        })
        run(app, directory)
    except Exception as exc:
        traceback.print_exc()
        path = directory / 'state.json'
        previous = json.loads(path.read_text()) if path.is_file() else {}
        write_json(path, dict(previous, phase='failed', message=str(exc)))
        if app:
            import omni.kit.app

            omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        if app:
            app.close()


if __name__ == '__main__':
    main()
