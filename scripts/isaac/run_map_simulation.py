#!/usr/bin/env python3
"""Place the annotated fleet in NVIDIA Full Warehouse and drive its Carter wheels."""

from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

from mission_language import msg

from mission_navigation import Navigation
from mission_video import FPS, MissionVideos, SIZE

PHYSICS_HZ = 60
ARRIVAL_RADIUS = 0.15


def write_json(path, value):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False))
    temp.replace(path)


def set_view(transform, target, offset, up):
    from pxr import Gf

    target = Gf.Vec3d(*target)
    matrix = Gf.Matrix4d().SetLookAt(target + Gf.Vec3d(*offset), target, Gf.Vec3d(*up))
    transform.Set(matrix.GetInverse())


def add_goal_cursor(stage, task, xy, material):
    from pxr import UsdGeom, UsdShade

    path = f'/World/Tasks/T{task}'
    marker = UsdGeom.Xform.Define(stage, path)
    marker.AddTranslateOp().Set((*xy, 0))
    UsdShade.MaterialBindingAPI.Apply(marker.GetPrim()).Bind(material)
    pointer = UsdGeom.Cone.Define(stage, path + '/Pointer')
    pointer.CreateRadiusAttr(0.29)
    pointer.CreateHeightAttr(0.54)
    pointer.AddTranslateOp().Set((0, 0, 1.27))
    pointer.AddRotateXOp().Set(180)
    ring = UsdGeom.BasisCurves.Define(stage, path + '/Footprint')
    ring.CreateTypeAttr('linear')
    angles = [math.tau * j / 40 for j in range(41)]
    ring.CreateCurveVertexCountsAttr([len(angles)])
    ring.CreatePointsAttr([(0.37 * math.cos(a), 0.37 * math.sin(a), 0.035) for a in angles])
    ring.CreateWidthsAttr([0.048])
    ring.SetWidthsInterpolation('constant')


def mark_goals(stage, spec, palette):
    from pxr import Sdf, UsdShade

    owners = {wp['task']: i for i, robot in enumerate(spec['robots'])
              for wp in robot['waypoints'] if wp['task'] is not None}
    positions = {}
    for task, entry in enumerate(spec['tasks'], 1):
        positions.setdefault(tuple(entry['position']), []).append(task)

    materials = {}
    for xy, tasks in positions.items():
        # Coincident tasks share a pin so their surfaces cannot flicker against each other.
        task = tasks[0]
        color = owners[task] % len(palette)
        if color not in materials:
            path = f'/World/Looks/Cursor{color}'
            material = UsdShade.Material.Define(stage, path)
            shader = UsdShade.Shader.Define(stage, path + '/Surface')
            shader.CreateIdAttr('UsdPreviewSurface')
            for channel in ('diffuseColor', 'emissiveColor'):
                shader.CreateInput(channel, Sdf.ValueTypeNames.Color3f).Set(palette[color])
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            materials[color] = material
        add_goal_cursor(stage, task, xy, materials[color])
    return positions


def drive(robot, waypoints, cursor, action, previous_speed, service_point):
    import numpy as np

    pos, q = robot.get_world_pose()
    x, y = float(pos[0]), float(pos[1])
    while cursor < len(waypoints):
        tx, ty = waypoints[cursor]
        lookahead = 0.36 if cursor + 1 < len(waypoints) else 0.07
        if math.hypot(tx - x, ty - y) > lookahead:
            break
        cursor += 1
    left = right = velocity = 0.0
    if cursor < len(waypoints):
        dx, dy = tx - x, ty - y
        w, a, b, c = map(float, q)
        yaw = math.atan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c))
        error = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        velocity = min(0.85, 2.4 * math.hypot(dx, dy)) * max(0.0, math.cos(error))
        if service_point is not None:
            # Brake for the actual task boundary, independent of Nav2 path resampling.
            distance = max(0.0, math.dist((x, y), service_point) - ARRIVAL_RADIUS)
            velocity = min(velocity, max(0.07, math.sqrt(2 * 0.35 * distance)))
        velocity = min(velocity, previous_speed + 0.65 / PHYSICS_HZ)
        if abs(error) > 0.4:
            velocity = 0.0
        angular = max(-1.1, min(1.1, 2.5 * error))
        left = (velocity - 0.2066 * angular) / 0.14
        right = (velocity + 0.2066 * angular) / 0.14
    robot.apply_wheel_actions(action(joint_velocities=np.array([left, right])))
    return cursor, velocity


def run(app, directory):
    import carb
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.robot.wheeled_robots.robots import WheeledRobot
    from isaacsim.storage.native import get_assets_root_path
    from omni.physx import get_physx_scene_query_interface
    from PIL import Image
    from pxr import Gf, Sdf, UsdGeom, UsdLux
    from mission_map import MissionMap

    spec = json.loads((directory / 'scene.json').read_text())
    os.environ['CVRP_LANGUAGE'] = spec.get('language', 'zh-CN')

    def save_state(data):
        write_json(directory / 'state.json', data)

    save_state({'phase': 'building', 'message': msg('Loading NVIDIA Full Warehouse')})
    asset_root = get_assets_root_path()
    if not asset_root:
        raise RuntimeError(msg('Could not reach the NVIDIA Isaac asset library.'))
    source = asset_root + spec['environment']
    source_layer = Sdf.Layer.FindOrOpen(source)
    if not source_layer:
        raise RuntimeError(msg('Could not load NVIDIA Full Warehouse: ') + source)
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    stage.GetRootLayer().subLayerPaths.append(source)
    print('Warehouse USD:', source, flush=True)
    world = World(stage_units_in_meters=1.0, physics_dt=1 / PHYSICS_HZ,
                  rendering_dt=1 / PHYSICS_HZ)
    floor = spec['bounds']
    center = np.mean(floor, axis=0)
    edges = [np.array(floor[i]) - floor[0] for i in (1, 3)]
    long, short = edges
    if np.linalg.norm(short) > np.linalg.norm(long):
        long, short = short, -long
    short_dir = short / np.linalg.norm(short)
    side = np.array([short_dir[1], -short_dir[0]])
    azimuth = math.radians(14)
    far = short_dir * math.cos(azimuth) + side * math.sin(azimuth)
    right_dir = np.array([far[1], -far[0]])
    elevation = math.radians(48)
    cut_height = 4.8
    target_z = cut_height / 2
    offsets = np.asarray(floor) - center
    projected_height = (np.ptp(offsets @ far) * math.sin(elevation)
                        + cut_height * math.cos(elevation))
    span = max(np.ptp(offsets @ right_dir), projected_height * 16 / 9) * 1.14
    distance = max(span, 35.0)
    overlook = (*(-far * distance * math.cos(elevation)), distance * math.sin(elevation))
    settings = carb.settings.get_settings()
    rep.orchestrator.set_capture_on_play(False)
    settings.set_bool('/rtx/sectionPlane/enabled', False)
    plane = [0.0, 0.0, -1.0, cut_height]
    settings.set_float_array('/rtx/sectionPlane/plane', plane)
    # Removing the ceiling also removes its lighting from the cutaway.
    # A broad directional light illuminates the floor without a visible backdrop.
    daylight = UsdLux.DistantLight.Define(stage, '/World/PlannerOverviewLight')
    daylight.CreateAngleAttr(12)
    daylight.AddRotateXYZOp().Set((18, -12, 0))
    daylight.CreateIntensityAttr(2200.0)
    palette = [(0.48, 0.85, 0.12), (0.04, 0.8, 0.68), (0.98, 0.46, 0.12),
               (0.55, 0.37, 0.9), (0.23, 0.56, 0.94), (0.9, 0.29, 0.56)]
    mission_map = MissionMap(directory, spec, palette)
    goal_locations = mark_goals(stage, spec, palette)
    robots = []
    for i, r in enumerate(spec['robots']):
        save_state({'phase': 'building', 'message': msg('Placing ') + r['name']})
        yaw = r['yaw']
        robot = WheeledRobot(
            prim_path=f'/World/Robots/R{i}', name=f'carter_{i}', create_robot=True,
            usd_path=asset_root + '/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd',
            wheel_dof_names=['joint_wheel_left', 'joint_wheel_right'],
            position=np.array([*r['start'], 0.10]),
            orientation=np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
        stage.GetPrimAtPath(f'/World/Robots/R{i}').SetDisplayName(r['name'])
        robots.append(world.scene.add(robot))

    # Each lens owns its transform for the entire run. The roof cut is a
    # render-product override so all cameras can sample one unchanged scene.
    mounts = {}
    cameras = {}
    products = []
    enabled_products = set()
    robot_views = list(range(len(robots)))
    for view in [None, *robot_views, 'aisle']:
        if view is None:
            path = '/World/PlannerOverview'
        elif view == 'aisle':
            path = '/World/PlannerAisle'
        else:
            path = f'/World/PlannerCamera{view + 1}'
        cam = UsdGeom.Camera.Define(stage, path)
        transform = cam.AddTransformOp()
        cameras[view] = path
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 10000))
        cam.CreateFocalLengthAttr(16)
        if view is None:
            cam.CreateProjectionAttr('orthographic')
            cam.CreateHorizontalApertureAttr(span * 10)
            cam.CreateVerticalApertureAttr(span * 10 * 9 / 16)
            set_view(transform, [*center, target_z], overlook, (0, 0, 1))
        else:
            cam.CreateProjectionAttr('perspective')
            cam.CreateHorizontalApertureAttr(32)
            cam.CreateVerticalApertureAttr(18)
            if view == 'aisle':
                set_view(transform, (-6, 10.5, 0.5), (0, -26, 5.2), (0, 0, 1))
            else:
                mounts[view] = transform

    def add_product(views):
        paths = [cameras[v] for v in views]
        if len(views) == 1:
            product = rep.create.render_product(paths[0], SIZE)
        else:
            product = rep.create.render_product_tiled(paths, SIZE)
        rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        rgb.attach(product)
        products.append((views, product, rgb))
        enabled_products.add(product.path)

    add_product([None])
    # Pack larger fleets in 2x2 tiles without moving a lens between robots.
    group_size = 1 if len(robots) <= 4 else 4
    for i in range(0, len(robots), group_size):
        add_product(robot_views[i:i + group_size])

    scene_query = get_physx_scene_query_interface()
    previous_pose = {}
    arm_lengths = {}

    def aim_robots(poses, elapsed):
        for i, (x, y, _, yaw) in enumerate(poses):
            dx, dy = math.cos(yaw), math.sin(yaw)
            # Sweep at lens height, above the Carter. Pull in before a rack or wall;
            # ease back out in simulation time after the turn clears it.
            height = 1.50
            reach = 2.15
            hit = scene_query.sweep_sphere_closest(
                0.18, (x, y, height), (-dx, -dy, 0.0), reach, True)
            if hit['hit']:
                reach = max(0.01, hit['distance'] - 0.05)
            if i in arm_lengths:
                last_reach, last_time = arm_lengths[i]
                reach = min(reach, last_reach + 1.5 * (elapsed - last_time))
            arm_lengths[i] = (reach, elapsed)
            prev = previous_pose.get(i)
            if prev and math.hypot(x-prev[0], y-prev[1]) < 0.0005 and (
                abs(math.remainder(yaw-prev[2], math.tau)) < 0.0003
            ) and abs(reach-prev[3]) < 0.001:
                continue
            # Frame the rear bumper inside the lower edge even with a shortened arm.
            pitch = min(math.radians(88), math.atan2(height, reach - 0.65) - math.radians(21))
            eye = Gf.Vec3d(x - reach * dx, y - reach * dy, height)
            forward = Gf.Vec3d(dx * math.cos(pitch), dy * math.cos(pitch), -math.sin(pitch))
            set_view(mounts[i], eye + forward, -forward, (0, 0, 1))
            previous_pose[i] = (x, y, yaw, reach)

    def overview_pixel(xy, z):
        scale = SIZE[0] / span
        delta = np.array(xy) - center
        vertical = np.dot(delta, far) * math.sin(elevation) + (z - target_z) * math.cos(elevation)
        return (round(SIZE[0] / 2 + scale * np.dot(delta, right_dir)),
                round(SIZE[1] / 2 - scale * vertical))

    task_labels = [(overview_pixel(xy, 1.54), '/'.join(f'T{i}' for i in ids))
                   for xy, ids in goal_locations.items()]

    def mark_overview(image, telemetry):
        from PIL import ImageDraw

        draw = ImageDraw.Draw(image)
        for (x, y), label in task_labels:
            draw.text((x+4, y-12), label, fill='white', stroke_width=2, stroke_fill='black')
        for i, row in enumerate(telemetry):
            x, y = overview_pixel(row['xy'], 0.45)
            color = tuple(round(channel * 255) for channel in palette[i % len(palette)])
            draw.ellipse((x-6, y-6, x+6, y+6), outline=color, width=2)
            draw.text((x+8, y-6), row['name'], fill='white', stroke_width=2, stroke_fill='black')

    def capture(views, poses, telemetry, elapsed, record, selected, initial, phase):
        map_image = mission_map.frame(telemetry, elapsed)
        map_temp = directory / 'live-map.tmp'
        live_map = directory / 'live-map.jpg'
        map_image.save(map_temp, 'JPEG', quality=88)
        map_temp.replace(live_map)
        if record:
            record.write(1, map_image)
        preview = map_image if selected == 'map' else None
        wanted = set(views) - {'map'}
        if wanted:
            aim_robots(poses, elapsed)
            if 'aisle' in wanted and products[-1][0] != ['aisle']:
                add_product(['aisle'])
            active = []
            for group, product, rgb in products:
                enabled = not wanted.isdisjoint(group)
                if enabled != (product.path in enabled_products):
                    product.hydra_texture.set_updates_enabled(enabled)
                    if enabled:
                        enabled_products.add(product.path)
                    else:
                        enabled_products.remove(product.path)
                if enabled:
                    active.append((group, rgb))
            rep.orchestrator.step(rt_subframes=24 if initial else 3, delta_time=0.0,
                                  pause_timeline=False)
            for group, rgb in active:
                pixels = rgb.get_data()
                if pixels is None or pixels.size == 0:
                    raise RuntimeError(msg('No frame received from the Isaac camera.'))
                columns = math.ceil(math.sqrt(len(group)))
                rows = math.ceil(len(group) / columns)
                if pixels.shape[1] != columns * SIZE[0] or pixels.shape[0] < rows * SIZE[1]:
                    raise RuntimeError(msg('Unexpected Isaac camera frame size.'))
                for tile, view in enumerate(group):
                    if view not in wanted:
                        continue
                    row, col = divmod(tile, columns)
                    x, y = col * SIZE[0], row * SIZE[1]
                    tile_pixels = pixels[y:y + SIZE[1], x:x + SIZE[0], :3]
                    image = Image.fromarray(np.ascontiguousarray(tile_pixels))
                    if view is None:
                        mark_overview(image, telemetry)
                    mission_map.camera_status(image, telemetry, elapsed, phase, view)
                    if record and view != 'aisle':
                        record.write(0 if view is None else view + 2, image)
                    if view == selected:
                        preview = image
        temp = directory / 'frame.tmp'
        if preview is map_image:
            temp.write_bytes(live_map.read_bytes())
        else:
            preview.save(temp, 'JPEG', quality=86)
        temp.replace(directory / 'frame.jpg')

    world.reset()
    for _ in range(12):
        world.step(render=False)
    initial_poses = [(*r['start'], 0.0, r['yaw']) for r in spec['robots']]
    aim_robots(initial_poses, 0.0)
    # Hydra initializes product defaults on the first render. Author the
    # cutaway after that initialization so the full roof never enters a recording.
    rep.orchestrator.step(rt_subframes=3, delta_time=0.0, pause_timeline=False)
    overview_product = stage.GetPrimAtPath(products[0][1].path)
    overview_product.CreateAttribute(
        'omni:rtx:scene:sectionPlane:plane', Sdf.ValueTypeNames.FloatArray).Set(plane)
    cutaway = overview_product.CreateAttribute(
        'omni:rtx:scene:sectionPlane:enabled', Sdf.ValueTypeNames.Bool)
    for _ in range(3):
        cutaway.Set(True)
        rep.orchestrator.step(rt_subframes=3, delta_time=0.0, pause_timeline=False)
        if cutaway.Get():
            break
    else:
        raise RuntimeError(msg('The warehouse overview camera could not cut away the roof.'))
    stage.GetRootLayer().Export(str(directory / 'warehouse.usd'))
    names = [r['name'] for r in spec['robots']]
    recorder = MissionVideos(directory, names) if spec['tasks'] else None

    if recorder:
        save_state({'phase': 'building', 'message': msg('Starting the Nav2 global planner')})
    navigation = Navigation(directory) if recorder else nullcontext()
    with navigation as nav, (recorder or nullcontext()):
        simulate(app, directory, spec, world, robots, ArticulationAction, recorder, capture,
                 save_state, nav)


class TaskProgress:
    """Advance only after uninterrupted stationary service at the assigned point."""

    def __init__(self, goals):
        self.goals = goals
        self.cursor = 0
        self.stationary_since = None
        self.holding = False

    def observe(self, xy, elapsed, stationary):
        while self.cursor < len(self.goals):
            goal = self.goals[self.cursor]
            self.holding = math.dist(xy, goal['xy']) <= ARRIVAL_RADIUS
            if not self.holding or not stationary:
                self.stationary_since = None
            if not self.holding:
                return
            if goal.get('dwell_seconds', 0) > 0:
                if not stationary:
                    return
                if self.stationary_since is None:
                    self.stationary_since = elapsed
                if self.remaining(elapsed) > 1e-9:
                    return
            self.cursor += 1
            self.stationary_since = None
            self.holding = False

    def remaining(self, elapsed):
        if not self.holding:
            return 0.0
        served = 0.0 if self.stationary_since is None else elapsed - self.stationary_since
        return max(0.0, self.goals[self.cursor].get('dwell_seconds', 0) - served)


def simulate(app, directory, spec, world, robots, action, recorder, capture, save_state, nav):
    goals = [[w for w in r['waypoints'] if w['task'] is not None] for r in spec['robots']]
    tasks = [TaskProgress(route) for route in goals]
    paths = [[] for _ in robots]
    indices = [0] * len(robots)
    commanded_speed = [0.0] * len(robots)
    due = [0.0] * len(robots)
    revisions = [0] * len(robots)
    elapsed, frame = 0.0, 0
    previous_view = last_state = None
    progress = [(0, tuple(r['start']), 0.0) for r in spec['robots']]
    while app.is_running():
        control = json.loads((directory / 'control.json').read_text())
        stopping = control.get('stop', False)
        initial = frame == 0
        running = control['play'] and not stopping
        view = control['view']
        if running and not initial:
            for _ in range(PHYSICS_HZ // FPS):
                for i, robot in enumerate(robots):
                    task = tasks[i]
                    goal = goals[i][task.cursor] if task.cursor < len(goals[i]) else None
                    stop = goal['xy'] if goal and goal.get('dwell_seconds', 0) > 0 else None
                    indices[i], commanded_speed[i] = drive(
                        robot, paths[i], indices[i], action, commanded_speed[i], stop)
                world.step(render=False)
                elapsed += 1 / PHYSICS_HZ
        poses = []
        telemetry = []
        complete = True
        blocked = failure = None
        requests = []
        for i, (robot, r) in enumerate(zip(robots, spec['robots'])):
            p, q = robot.get_world_pose()
            w, a, b, c = map(float, q)
            yaw = math.atan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c))
            poses.append((*map(float, p[:3]), yaw))
            xy = [float(p[0]), float(p[1])]
            if not all(math.isfinite(v) for v in xy):
                raise RuntimeError(r['name'] + msg(' returned an invalid physics pose.'))
            if not math.isfinite(float(p[2])) or p[2] < -2:
                detail = msg(' left the warehouse floor. Check the map and start position.')
                raise RuntimeError(r['name'] + detail)
            task = tasks[i]
            before = task.cursor
            speed = math.hypot(*robot.get_linear_velocity()[:2])
            if running:
                stationary = speed <= 0.02 and abs(robot.get_angular_velocity()[2]) <= 0.03
                task.observe(xy, elapsed, stationary)
            if task.cursor != before or (task.holding and paths[i]):
                paths[i] = []
                due[i] = elapsed
            remaining = goals[i][task.cursor:]
            if remaining:
                if running and not task.holding and elapsed + 1e-6 >= due[i]:
                    requests.append((i, r['name'], xy, remaining[0]['xy']))
                complete = False
                last_cursor, last_xy, last_time = progress[i]
                advanced = last_cursor != task.cursor or math.dist(last_xy, xy) > 0.16
                if task.stationary_since is not None or advanced:
                    progress[i] = (task.cursor, xy, elapsed)
                elif elapsed - last_time > 22:
                    blocked = r['name']
            if not goals[i]:
                status = 'idle'
            elif not remaining:
                status = 'done'
            elif stopping:
                status = 'stopped'
            elif r['name'] == blocked:
                status = 'blocked'
            elif not running:
                status = 'paused'
            elif task.holding:
                status = 'braking' if task.stationary_since is None else 'dwelling'
            else:
                status = 'moving' if speed > 0.04 else 'turning'
            telemetry.append({
                'name': r['name'], 'xy': xy, 'yaw': yaw, 'speed': round(speed, 3),
                'status': status, 'next_task': remaining[0]['task'] if remaining else None,
                'dwell_remaining': round(task.remaining(elapsed), 3),
                'done': [w['task'] for w in goals[i][:task.cursor]],
            })
        if requests:
            # Compute from each actual pose to its current assigned task. Never drive or
            # draw the allocation solver's polyline when a Nav2 result is unavailable.
            try:
                fresh = nav.paths([row[1:] for row in requests])
            except (OSError, RuntimeError) as exc:
                for i, *_ in requests:
                    paths[i] = []
                    telemetry[i]['status'] = 'blocked'
                failure = str(exc)
            else:
                for i, name, *_ in requests:
                    paths[i] = fresh[name]
                    indices[i] = 0
                    due[i] = elapsed + 1.0
                    revisions[i] += 1
        for i, row in enumerate(telemetry):
            row['nav2_path'] = paths[i]
            row['plan_revision'] = revisions[i]
        phase = 'stopped' if stopping else 'completed' if complete and running else (
            'running' if running else 'paused')
        if failure or blocked:
            phase = 'failed'
        phase_changed = last_state and (last_state['phase'] == 'running') != running
        if running or initial or view != previous_view or phase_changed:
            recording = recorder if initial or running else None
            views = [None, *range(len(robots))] if recording else [view]
            if view not in views:
                views.append(view)
            capture(views, poses, telemetry, elapsed, recording, view,
                    initial or view != previous_view, phase)
            if recording:
                recorder.frames += 1
            frame += 1
            previous_view = view
        state = {'phase': phase, 'time': round(elapsed, 3), 'robots': telemetry, 'frame': frame}
        if blocked or failure:
            state['message'] = failure or (
                blocked + msg(' remains blocked. Adjust the start or route.'))
        if phase in ('completed', 'stopped', 'failed') and recorder and recorder.frames:
            save_state(dict(state, phase='encoding', message=msg('Saving recordings')))
            state['videos'] = recorder.finish()
            state['video_frames'] = recorder.frames
            state['video_fps'] = FPS
        if state != last_state:
            save_state(state)
            last_state = state
        if phase in ('completed', 'stopped', 'failed'):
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
