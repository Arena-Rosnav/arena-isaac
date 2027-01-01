"""Render-only mode: physics moves nothing, pose packets on isaac/render/poses each render one frame, stamped with the packet's sim time."""

from __future__ import annotations

import collections
import functools
import itertools
import json
import math
import time
import typing
from collections.abc import Iterable, Mapping, Sequence

import numpy as np

if typing.TYPE_CHECKING:
    import rclpy.node
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import Quaternion, Vector3
    from isaacsim import SimulationApp
    from pxr import Sdf, Usd
    from rclpy.publisher import Publisher
    from sensor_msgs.msg import Image, LaserScan, PointCloud2
    from tf2_msgs.msg import TFMessage

    from isaac_utils.graphs.sensors.camera import CameraTopics, SensorCamera
    from isaac_utils.graphs.sensors.lidar import SensorLidar

    _Shown = tuple[float, float, Mapping[tuple[int | None, str], Time]]

ENABLED = False
SYNC = False
WRITE = 'fabric'
WORLD = 'world'
SENSOR_TYPES = frozenset({'camera', 'depth_camera', 'rgbd_camera', 'gpu_lidar'})
RETURNS_PER_BEAM = 64
MAX_QUEUED = 100
MAX_STEP_S = 1.0
SCAN_PERIOD_S = 0.1
MAX_SCAN_UPDATES = 4
MAX_GATHER_S = 0.1
OWNER: int | None = None


class _Camera(typing.NamedTuple):
    prim_path: str
    rgb: typing.Any
    depth: typing.Any
    reference: typing.Any
    topics: CameraTopics
    frame: str
    period: float
    width: int
    height: int
    fx: float
    fy: float
    owner: int | None


class _Lidar(typing.NamedTuple):
    prim_path: str
    output: typing.Any
    scan_topic: str
    points_topic: str
    frame: str
    period: float
    angle_min: float
    angle_max: float
    samples: int
    range_min: float
    range_max: float
    owner: int | None


_cameras: dict[str, _Camera] = {}
_pending_cameras: list[tuple[SensorCamera, str, int | None]] = []
_lidars: dict[str, _Lidar] = {}
_pending_lidars: list[tuple[SensorLidar, str, int | None]] = []


def register_lidar(sensor: SensorLidar, base_topic: str) -> None:
    """Publish every scan `sensor` finishes as a LaserScan stamped with the packet it shows."""
    _pending_lidars.append((sensor, base_topic, OWNER))


def _attach_lidar(sensor: SensorLidar, base_topic: str, owner: int | None) -> _Lidar | None:
    if sensor.prim_path_scan is None:
        return None
    output = sensor.scan_output()
    if output is None:
        return None
    scan_topic, points_topic = sensor.topics(base_topic)
    config = sensor.config
    return _Lidar(
        prim_path=sensor.prim_path_scan,
        output=output,
        scan_topic=scan_topic,
        points_topic=points_topic,
        frame=sensor.frame_id,
        period=1.0 / sensor.scan_rate,
        angle_min=config.horizontal.min_angle,
        angle_max=config.horizontal.max_angle,
        samples=config.horizontal.samples,
        range_min=config.range.min,
        range_max=config.range.max,
        owner=owner,
    )


def scan_ranges(azimuth: np.ndarray, elevation: np.ndarray, distance: np.ndarray, lidar: _Lidar) -> np.ndarray:
    """Median of up to RETURNS_PER_BEAM scan plane returns per beam of linspace(angle_min, angle_max, samples), inf where none, -inf below range_min."""
    ranges = np.full(lidar.samples, np.inf, dtype=np.float32)
    if distance.size == 0:
        return ranges
    stride = max(1, distance.size // (lidar.samples * RETURNS_PER_BEAM))
    azimuth, elevation, distance = azimuth[::stride], elevation[::stride], distance[::stride]
    plane = elevation[np.argmin(np.abs(elevation))]
    step = math.degrees(lidar.angle_max - lidar.angle_min) / max(lidar.samples - 1, 1)
    position = (azimuth - math.degrees(lidar.angle_min)) / step
    nearest = np.rint(position)
    keep = (np.abs(elevation - plane) < 0.05) & (nearest >= 0) & (nearest < lidar.samples)
    beam, planar = nearest[keep].astype(np.int64), distance[keep] * np.cos(np.radians(elevation[keep]))
    if beam.size == 0:
        return ranges
    order = np.lexsort((planar, beam))
    beam, planar = beam[order], planar[order]
    starts = np.flatnonzero(np.r_[True, beam[1:] != beam[:-1]])
    counts = np.diff(np.r_[starts, beam.size])
    ranges[beam[starts]] = planar[starts + counts // 2]
    ranges[ranges < lidar.range_min] = -np.inf
    ranges[ranges > lidar.range_max] = np.inf
    return ranges


def register_camera(sensor: SensorCamera, base_topic: str) -> None:
    """Render `sensor` on every packet its period is due, published on its image and camera_info topics."""
    _pending_cameras.append((sensor, base_topic, OWNER))


def _attach(sensor: SensorCamera, base_topic: str, owner: int | None) -> _Camera | None:
    import omni.replicator.core as rep

    camera = sensor.camera
    if camera is None or sensor.prim_path is None:
        return None
    render_product = camera._render_product_path

    def annotator(name: str) -> rep.annotators.Annotator:
        created = rep.AnnotatorRegistry.get_annotator(name)
        created.attach([render_product])
        return created

    topics = sensor.topics(base_topic)
    rgb = annotator('rgb') if topics.image is not None else None
    depth = annotator('distance_to_image_plane') if topics.depth is not None else None
    reference = annotator('ReferenceTime')
    width, height = sensor.config.image.width, sensor.config.image.height
    focal = camera.get_focal_length()
    fx = width * focal / camera.get_horizontal_aperture()
    fy = height * focal / camera.get_vertical_aperture()
    return _Camera(
        prim_path=sensor.prim_path,
        rgb=rgb,
        depth=depth,
        reference=reference,
        topics=topics,
        frame=f'{sensor.robot_base_frame}{sensor.optical_frame}',
        period=1.0 / sensor.config.update_rate,
        width=width,
        height=height,
        fx=fx,
        fy=fy,
        owner=owner,
    )


def env_of(prim_path: str) -> str:
    """The env component of a /World prim path."""
    return prim_path.removeprefix('/World/').split('/')[0]


def shown_at(updates: Sequence[_Shown], moment: float, key: tuple[int | None, str]) -> Time | None:
    """The packet `key` showed during the update whose interval holds `moment`."""
    for before, after, shown in reversed(updates):
        if before + 1e-4 < moment <= after + 1e-4:
            return shown.get(key)
    return None


def next_packet(drawn: Sequence[float]) -> float | None:
    """When an env sends its next packet at the latest, by the stamps of its last `drawn` ones, None before its second."""
    steps = [after - before for before, after in itertools.pairwise(drawn) if after > before]
    return drawn[-1] + max(steps) if steps else None


def next_moment(queued: Sequence[tuple[str, float]], due: Mapping[str, float]) -> tuple[list[int], list[str]]:
    """The queued (env, stamp) packets of the earliest moment, one per env, and the envs whose packet of that moment is `due` and still out."""
    heads: dict[str, int] = {}
    for index, (env, _) in enumerate(queued):
        heads.setdefault(env, index)
    moment = min(queued[index][1] for index in heads.values())
    chosen = [index for index in heads.values() if queued[index][1] <= moment + 1e-6]
    return chosen, [env for env, stamp in due.items() if env not in heads and stamp <= moment + 1e-6]


def clock_step(clock: float, moved: Iterable[tuple[float, float]], past: float) -> float:
    """How far Isaac's `clock` moves with a frame of packets that `moved` (advance, stamp): the largest advance, landing `past` its stamp in step with the scans."""
    advance, stamp = max(moved, default=(0.0, 0.0))
    if advance <= 0.0:
        return 0.0
    step = min(advance, MAX_STEP_S - SCAN_PERIOD_S)
    step += math.remainder(stamp + past - clock - step, SCAN_PERIOD_S)
    return step if step > 1e-4 else step + SCAN_PERIOD_S


def next_due(now: float, due: float, period: float, early: float) -> float | None:
    """When the output after one at `now` is due, None while `now` is more than `early` before `due`."""
    if now < due - early and due - now <= 2 * period:
        return None
    return (due if abs(now - due) < period else now) + period


def missing_scans(started: Mapping[str, float], periods: Mapping[str, float], now: float) -> list[str]:
    """The lidars whose next scan is complete at `now` on Isaac's clock, by when their last one `started`."""
    return [path for path, period in periods.items() if path in started and now > started[path] + 2 * period - 1e-6]


def packet_env(packet: TFMessage) -> str:
    """The env of the prims a non-empty packet places."""
    from isaac_utils.utils.path import world_path

    head = next(iter(packet.transforms))
    return env_of(world_path(head.child_frame_id if head.header.frame_id == WORLD else head.header.frame_id))


def strip_physics(stage: Usd.Stage, root: Sdf.Path) -> int:
    """Make everything at and below `root` visual only, returns how many physics schemas it switched off."""
    from pxr import Usd, UsdPhysics

    stripped = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            stripped += 1
        if prim.HasAPI(UsdPhysics.RigidBodyAPI) and UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get() is not False:
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(False)
            stripped += 1
        if prim.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is not False:
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
            stripped += 1
        if prim.IsA(UsdPhysics.Joint) and UsdPhysics.Joint(prim).GetJointEnabledAttr().Get() is not False:
            UsdPhysics.Joint(prim).CreateJointEnabledAttr().Set(False)
            stripped += 1
    return stripped


class _Target(typing.NamedTuple):
    usd_translate: typing.Any
    usd_orient: typing.Any
    double_t: bool
    double_q: bool
    fabric: typing.Any
    offset: np.ndarray | None
    parent_inv: np.ndarray
    scale: np.ndarray


def _seconds(packet: TFMessage) -> float:
    stamp = next(iter(packet.transforms)).header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def _matrix(t: Vector3, q: Quaternion) -> np.ndarray:
    """Row-vector 4x4 of a translation and a unit quaternion, the USD convention."""
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.identity(4)
    m[0, :3] = (1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w))
    m[1, :3] = (2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w))
    m[2, :3] = (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y))
    m[3, :3] = (t.x, t.y, t.z)
    return m


def points(depth: np.ndarray, fx: float, fy: float) -> np.ndarray:
    """Optical frame xyz of every pixel of a depth image."""
    height, width = depth.shape
    x = (np.arange(width, dtype=np.float32) - width / 2) / fx
    y = (np.arange(height, dtype=np.float32) - height / 2) / fy
    return np.stack((depth * x, depth * y[:, None], depth), axis=-1).astype(np.float32)


class Mirror:
    """Applies pose packets, renders, and publishes each finished camera frame with the stamp of the packet it shows, per owner node (the ROS domain a sensor was spawned from)."""

    def __init__(self, nodes: Mapping[int | None, rclpy.node.Node]) -> None:
        import carb.settings
        import omni.timeline
        import omni.usd
        import usdrt
        from omni.kit.loop import _loop
        from pxr import Tf, Usd
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self._nodes = nodes
        self._image_type = Image
        self._info_type = CameraInfo
        self._cloud_type = PointCloud2
        self._cloud_fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, name in enumerate('xyz')]
        self._string_type = String
        self._stage = omni.usd.get_context().get_stage()
        self._rt_stage = usdrt.Usd.Stage.Attach(omni.usd.get_context().get_stage_id())
        self._usdrt = usdrt
        self._timeline = omni.timeline.get_timeline_interface()
        self._loop = _loop.acquire_loop_interface()
        carb.settings.get_settings().set('/persistent/simulation/minFrameRate', round(1.0 / MAX_STEP_S))
        self._packets: dict[int | None, collections.deque[TFMessage]] = {owner: collections.deque() for owner in nodes}
        for owner, node in nodes.items():
            node.create_subscription(TFMessage, 'isaac/render/poses', functools.partial(self._on_packet, owner), QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self._manifests = [node.create_publisher(String, 'isaac/render/cameras', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)) for node in nodes.values()]
        self._stats = next(iter(nodes.values())).create_publisher(String, 'isaac/render/stats', 100)
        self._publishers: dict[tuple[int | None, str], Publisher] = {}
        self._targets: dict[tuple[str, str], _Target | None] = {}
        self._shown: dict[tuple[int | None, str], Time] = {}
        self._updates: collections.deque[_Shown] = collections.deque(maxlen=256)
        self._physics_updates: collections.deque[_Shown] = collections.deque(maxlen=256)
        self._next_due: dict[str, float] = {}
        self._last_stamp: dict[int | None, float] = {}
        self._env_stamps: dict[int | None, dict[str, collections.deque[float]]] = {owner: collections.defaultdict(lambda: collections.deque(maxlen=6)) for owner in nodes}
        self._gathering: dict[int | None, float] = {}
        self._interval: dict[int | None, float] = {}
        self._resynced: set[Sdf.Path] = set()
        self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_changed, self._stage)
        self._published_manifest: list[dict[str, object]] | None = None
        self._reference = -1.0
        self._scan_type = LaserScan
        self._scan_frames: dict[str, tuple[int, int, int]] = {}
        self._scan_started: dict[str, float] = {}
        self._scans_missed = 0
        self._dropping = False

    def _on_packet(self, owner: int | None, packet: TFMessage) -> None:
        if not packet.transforms:
            return
        packets = self._packets[owner]
        if len(packets) >= MAX_QUEUED:
            packets.popleft()
            if not self._dropping:
                self._dropping = True
                self._nodes[owner].get_logger().warning(f'render poses arrive faster than isaac draws them, dropping the oldest beyond {MAX_QUEUED}')
        packets.append(packet)

    def _on_changed(self, notice: Usd.Notice.ObjectsChanged, _sender: Usd.Stage) -> None:
        self._resynced.update(notice.GetResyncedPaths())

    def _visual_only(self) -> None:
        if not self._resynced:
            return
        paths, self._resynced = self._resynced, set()
        for path in paths:
            if self._stage.GetPrimAtPath(path).IsValid():
                strip_physics(self._stage, path)
        self._resynced.clear()
        self._targets.clear()

    def _sync_cameras(self) -> None:
        while _pending_cameras:
            sensor, base_topic, owner = _pending_cameras.pop()
            camera = _attach(sensor, base_topic, owner)
            if camera is not None:
                _cameras[camera.prim_path] = camera
        while _pending_lidars:
            sensor, base_topic, owner = _pending_lidars.pop()
            lidar = _attach_lidar(sensor, base_topic, owner)
            if lidar is not None:
                _lidars[lidar.prim_path] = lidar
        for path in [path for path in _cameras if not self._stage.GetPrimAtPath(path).IsValid()]:
            del _cameras[path]
        for path in [path for path in _lidars if not self._stage.GetPrimAtPath(path).IsValid()]:
            del _lidars[path]
            self._scan_frames.pop(path, None)
            self._scan_started.pop(path, None)
        manifest: list[dict[str, object]] = [{'topic': c.topics.image or c.topics.depth, 'info_topic': c.topics.info, 'period': c.period, 'depth': 1 if SYNC else 2} for c in _cameras.values()]
        manifest += [{'topic': lidar.scan_topic, 'type': 'sensor_msgs/msg/LaserScan', 'period': lidar.period, 'depth': 2} for lidar in _lidars.values()]
        if manifest != self._published_manifest:
            self._published_manifest = manifest
            for publisher in self._manifests:
                publisher.publish(self._string_type(data=json.dumps(manifest)))

    def drawn_time(self, owner: int | None) -> float | None:
        """The stamp of the last packet drawn for `owner`, None before the first."""
        return self._last_stamp.get(owner)

    def pending(self) -> bool:
        return any(self._packets.values())

    def _take(self, owner: int | None) -> list[TFMessage]:
        """The packets of the next moment of `owner`, none while one that is due from an env on the stage is out for less than MAX_GATHER_S."""
        from isaac_utils.utils.path import world_path

        packets, stamps = self._packets[owner], self._env_stamps[owner]
        if not packets:
            return []
        queued = [(packet_env(packet), _seconds(packet)) for packet in packets]
        chosen, out = next_moment(queued, {env: due for env, drawn in stamps.items() if (due := next_packet(drawn)) is not None})
        now = time.monotonic()
        if any(self._stage.GetPrimAtPath(world_path(env)).IsValid() for env in out) and now - self._gathering.setdefault(owner, now) < MAX_GATHER_S:
            return []
        self._gathering.pop(owner, None)
        for env in out:
            del stamps[env]
        for index in chosen:
            env, stamp = queued[index]
            if stamps[env] and stamp < stamps[env][-1]:
                stamps[env].clear()
            stamps[env].append(stamp)
        taken = [packets[index] for index in chosen]
        for index in sorted(chosen, reverse=True):
            del packets[index]
        return taken

    def _resolve(self, parent: str, child: str) -> _Target | None:
        from pxr import UsdGeom

        from isaac_utils.graphs.sensors import resolve_link_prim
        from isaac_utils.utils import geom
        from isaac_utils.utils.path import world_path

        offset = None
        if parent == WORLD:
            path = geom._normalize_prim_path(world_path(child))
            with geom._robot_articulation_registry_lock:
                root_offset = geom._robot_root_offsets.get(path)
            if root_offset is not None:
                offset = np.array(root_offset)
            path = geom._resolve_robot(path)
        else:
            path = resolve_link_prim(world_path(parent), child)
        prim = self._stage.GetPrimAtPath(path)
        if not prim.IsValid():
            return None
        xf = UsdGeom.Xformable(prim)
        ops = {op.GetOpType(): op for op in xf.GetOrderedXformOps()}
        scale = ops.get(UsdGeom.XformOp.TypeScale)
        scale_value = scale.Get() if scale is not None else None
        if UsdGeom.XformOp.TypeTranslate not in ops or UsdGeom.XformOp.TypeOrient not in ops or len(ops) > 3:
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
            if scale_value is not None:
                xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(scale_value)
            ops = {op.GetOpType(): op for op in xf.GetOrderedXformOps()}
        parent_world = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim.GetParent())) if parent == WORLD else np.identity(4)
        rt_prim = self._rt_stage.GetPrimAtPath(str(path))
        fabric = rt_prim.CreateAttribute('omni:fabric:localMatrix', self._usdrt.Sdf.ValueTypeNames.Matrix4d, True) if rt_prim.IsValid() else None
        translate, orient = ops[UsdGeom.XformOp.TypeTranslate], ops[UsdGeom.XformOp.TypeOrient]
        return _Target(
            translate.GetAttr(),
            orient.GetAttr(),
            translate.GetPrecision() == UsdGeom.XformOp.PrecisionDouble,
            orient.GetPrecision() == UsdGeom.XformOp.PrecisionDouble,
            fabric,
            offset,
            np.linalg.inv(parent_world),
            np.diag([*(scale_value if scale_value is not None else (1.0, 1.0, 1.0)), 1.0]),
        )

    def _target(self, parent: str, child: str) -> _Target | None:
        key = (parent, child)
        if key not in self._targets:
            self._targets[key] = self._resolve(parent, child)
        return self._targets[key]

    def _apply(self, packet: TFMessage) -> int:
        from pxr import Gf, Sdf

        usdrt = self._usdrt
        written = 0
        with Sdf.ChangeBlock():
            for transform in packet.transforms:
                target = self._target(transform.header.frame_id, transform.child_frame_id)
                if target is None:
                    continue
                m = _matrix(transform.transform.translation, transform.transform.rotation)
                if target.offset is not None:
                    m = target.offset @ m
                local = m @ target.parent_inv
                if WRITE == 'fabric' and target.fabric is not None:
                    target.fabric.Set(usdrt.Gf.Matrix4d(*(target.scale @ local).flatten().tolist()))
                else:
                    gf = Gf.Matrix4d(*local.flatten().tolist())
                    translation = gf.ExtractTranslation()
                    quat = gf.ExtractRotationQuat().GetNormalized()
                    target.usd_translate.Set(Gf.Vec3d(translation) if target.double_t else Gf.Vec3f(translation))
                    target.usd_orient.Set(Gf.Quatd(quat.GetReal(), quat.GetImaginary()) if target.double_q else Gf.Quatf(quat.GetReal(), Gf.Vec3f(quat.GetImaginary())))
                written += 1
        return written

    def _update(self, app: SimulationApp, step: float) -> None:
        """One rendered update of `step` seconds, remembering the timeline and physics intervals it covered and the packet the stage showed."""
        from isaacsim.core.simulation_manager import SimulationManager

        before, physics_before = self._timeline.get_current_time(), SimulationManager.get_simulation_time()
        if SYNC:
            import omni.replicator.core as rep

            rep.orchestrator.step(rt_subframes=1, pause_timeline=False, delta_time=0.0)
        else:
            self._loop.set_manual_step_size(step)
            app.update()
        if self._shown:
            shown = dict(self._shown)
            self._updates.append((before, self._timeline.get_current_time(), shown))
            self._physics_updates.append((physics_before, SimulationManager.get_simulation_time(), shown))

    def _publish_ready(self) -> int:
        published = 0
        for camera in list(_cameras.values()):
            reference = camera.reference.get_data()
            if not isinstance(reference, dict) or not reference.get('referenceTimeDenominator'):
                continue
            seconds = float(reference['referenceTimeNumerator']) / float(reference['referenceTimeDenominator'])
            self._reference = seconds
            stamp = shown_at(self._updates, seconds, (camera.owner, env_of(camera.prim_path)))
            if stamp is None:
                continue
            now = stamp.sec + stamp.nanosec * 1e-9
            due = next_due(now, self._next_due.get(camera.prim_path, now), camera.period, self._interval.get(camera.owner, 0.0) / 2)
            if due is None:
                continue
            rgb, depth = (None if annotator is None else annotator.get_data() for annotator in (camera.rgb, camera.depth))
            if any(annotator is not None and (not isinstance(data, np.ndarray) or data.size == 0) for annotator, data in ((camera.rgb, rgb), (camera.depth, depth))):
                continue
            self._next_due[camera.prim_path] = due
            self._send(camera, stamp, rgb, depth)
            published += 1
        return published

    def _publish_scans(self) -> int:
        from isaacsim.sensors.experimental.rtx import generic_model_output, parse_generic_model_output_data

        published = 0
        for lidar in list(_lidars.values()):
            data, _ = lidar.output.get_data('generic-model-output')
            if data is None or data.size == 0:
                continue
            gmo = parse_generic_model_output_data(data)
            if gmo.magicNumber != generic_model_output.getMagicNumberGMO():
                continue
            started = int(gmo.timestampNs) * 1e-9
            stamp = shown_at(self._physics_updates, started + lidar.period / 2, (lidar.owner, env_of(lidar.prim_path)))
            if stamp is None:
                continue
            frame = (int(gmo.frameId), stamp.sec, stamp.nanosec)
            last = self._scan_frames.get(lidar.prim_path)
            if last is None or last[0] != frame[0]:
                self._scan_started[lidar.prim_path] = started
            if last is not None and (last[0] == frame[0] or last[1:] == frame[1:]):
                continue
            self._scan_frames[lidar.prim_path] = frame
            now = stamp.sec + stamp.nanosec * 1e-9
            due = next_due(now, self._next_due.get(lidar.prim_path, now), lidar.period, lidar.period / 2)
            if due is None:
                continue
            self._next_due[lidar.prim_path] = due
            count = int(gmo.numElements)
            azimuth, elevation, distance = (np.asarray(values, dtype=np.float64)[:count] for values in (gmo.x, gmo.y, gmo.z))
            ranges = scan_ranges(azimuth, elevation, distance, lidar)
            self._publisher(lidar.owner, self._scan_type, lidar.scan_topic).publish(self._scan(lidar, stamp, ranges))
            if (publisher := self._publisher(lidar.owner, self._cloud_type, lidar.points_topic)).get_subscription_count():
                publisher.publish(self._lidar_cloud(lidar, stamp, ranges))
            published += 1
        return published

    def _missing_scans(self) -> list[str]:
        from isaacsim.core.simulation_manager import SimulationManager

        if not self._scan_started:
            return []
        return missing_scans(self._scan_started, {path: lidar.period for path, lidar in _lidars.items()}, SimulationManager.get_simulation_time())

    def _await_scans(self, app: SimulationApp) -> tuple[int, int]:
        """Up to MAX_SCAN_UPDATES updates with the clock standing while a scan is missing, and the camera frames and scans they published."""
        published = scans = 0
        for _ in range(MAX_SCAN_UPDATES):
            if not self._missing_scans():
                return published, scans
            self._update(app, 0.0)
            published += self._publish_ready()
            scans += self._publish_scans()
        if missing := self._missing_scans():
            self._scans_missed += len(missing)
            for path in missing:
                del self._scan_started[path]
            next(iter(self._nodes.values())).get_logger().warning(f'{self._scans_missed} lidar scans did not arrive so far', throttle_duration_sec=60.0)
        return published, scans

    def _scan(self, lidar: _Lidar, stamp: Time, ranges: np.ndarray) -> LaserScan:
        scan = self._scan_type()
        scan.header.stamp = stamp
        scan.header.frame_id = lidar.frame
        scan.angle_min, scan.angle_max = lidar.angle_min, lidar.angle_max
        scan.angle_increment = (lidar.angle_max - lidar.angle_min) / max(lidar.samples - 1, 1)
        scan.scan_time = lidar.period
        scan.range_min, scan.range_max = lidar.range_min, lidar.range_max
        scan.ranges = ranges.tolist()
        return scan

    def _lidar_cloud(self, lidar: _Lidar, stamp: Time, ranges: np.ndarray) -> PointCloud2:
        angles = np.linspace(lidar.angle_min, lidar.angle_max, lidar.samples)
        hit = np.isfinite(ranges)
        xyz = np.stack((ranges[hit] * np.cos(angles[hit]), ranges[hit] * np.sin(angles[hit]), np.zeros(hit.sum())), axis=-1).astype(np.float32)
        cloud = self._cloud_type()
        cloud.header.stamp = stamp
        cloud.header.frame_id = lidar.frame
        cloud.height, cloud.width = 1, len(xyz)
        cloud.fields = self._cloud_fields
        cloud.point_step = 12
        cloud.row_step = 12 * len(xyz)
        cloud.data = xyz.tobytes()
        cloud.is_dense = True
        return cloud

    def _publisher(self, owner: int | None, msg_type: type, topic: str) -> Publisher:
        publisher = self._publishers.get((owner, topic))
        if publisher is None:
            publisher = self._publishers[owner, topic] = self._nodes[owner].create_publisher(msg_type, topic, 10)
        return publisher

    def _image(self, camera: _Camera, stamp: Time, encoding: str, pixels: np.ndarray) -> Image:
        pixels = np.ascontiguousarray(pixels)
        image = self._image_type()
        image.header.stamp = stamp
        image.header.frame_id = camera.frame
        image.height, image.width = pixels.shape[0], pixels.shape[1]
        image.encoding = encoding
        image.step = pixels.nbytes // pixels.shape[0]
        image.data = pixels.tobytes()
        return image

    def _cloud(self, camera: _Camera, stamp: Time, depth: np.ndarray) -> PointCloud2:
        height, width = depth.shape
        cloud = self._cloud_type()
        cloud.header.stamp = stamp
        cloud.header.frame_id = camera.frame
        cloud.height, cloud.width = height, width
        cloud.fields = self._cloud_fields
        cloud.point_step = 12
        cloud.row_step = 12 * width
        cloud.data = points(depth, camera.fx, camera.fy).tobytes()
        cloud.is_dense = False
        return cloud

    def _send(self, camera: _Camera, stamp: Time, rgb: np.ndarray | None, depth: np.ndarray | None) -> None:
        topics = camera.topics
        if rgb is not None and topics.image is not None:
            self._publisher(camera.owner, self._image_type, topics.image).publish(self._image(camera, stamp, 'rgb8', rgb[:, :, :3]))
        if depth is not None and topics.depth is not None:
            depth = depth.reshape(camera.height, camera.width).astype(np.float32)
            self._publisher(camera.owner, self._image_type, topics.depth).publish(self._image(camera, stamp, '32FC1', depth))
            if topics.points is not None and (publisher := self._publisher(camera.owner, self._cloud_type, topics.points)).get_subscription_count():
                publisher.publish(self._cloud(camera, stamp, depth))
        info = self._info_type()
        info.header.stamp = stamp
        info.header.frame_id = camera.frame
        info.width, info.height = camera.width, camera.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        cx, cy = camera.width / 2.0, camera.height / 2.0
        info.k = [camera.fx, 0.0, cx, 0.0, camera.fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [camera.fx, 0.0, cx, 0.0, 0.0, camera.fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self._publisher(camera.owner, self._info_type, topics.info).publish(info)

    def idle(self, app: SimulationApp) -> float:
        self._visual_only()
        self._sync_cameras()
        self._update(app, 0.0)
        self._publish_ready()
        self._publish_scans()
        return 0.005 if self._shown else 0.05

    def render(self, app: SimulationApp) -> bool:
        """Draw the next moment of every owner, False when none is complete yet."""
        from isaacsim.core.simulation_manager import SimulationManager
        from peds import runtime as pedestrian_runtime

        from isaac_utils.utils import loop_rates

        heads = [(owner, packet) for owner in self._packets for packet in self._take(owner)]
        if not heads:
            return False
        self._visual_only()
        self._sync_cameras()
        t0 = time.perf_counter()
        written = sum(self._apply(packet) for _, packet in heads)
        t1 = time.perf_counter()
        now = 0.0
        moved: list[tuple[float, float]] = []
        for owner, packet in heads:
            stamp, now = next(iter(packet.transforms)).header.stamp, _seconds(packet)
            last = self._last_stamp.get(owner)
            if last is not None and now > last:
                self._interval[owner] = now - last
                moved.append((now - last, now))
            if last is None or not last - MAX_STEP_S < now < last:
                self._last_stamp[owner] = now
            env = packet_env(packet)
            pedestrian_runtime.draw_env(now, owner, env)
            self._shown[owner, env] = stamp
        t2 = time.perf_counter()
        self._update(app, clock_step(SimulationManager.get_simulation_time(), moved, loop_rates.physics_dt))
        t3 = time.perf_counter()
        published = self._publish_ready()
        scans = self._publish_scans()
        late_published, late = self._await_scans(app)
        published, scans = published + late_published, scans + late
        t4 = time.perf_counter()
        self._stats.publish(
            self._string_type(
                data=json.dumps(
                    {
                        'stamp': now,
                        'prims': written,
                        'cameras': published,
                        'scans': scans,
                        'scans_missed': self._scans_missed,
                        'packets': len(heads),
                        'queued': sum(len(packets) for packets in self._packets.values()),
                        'reference': self._reference,
                        'timeline': self._timeline.get_current_time(),
                        'apply_ms': (t1 - t0) * 1e3,
                        'peds_ms': (t2 - t1) * 1e3,
                        'render_ms': (t3 - t2) * 1e3,
                        'publish_ms': (t4 - t3) * 1e3,
                        'wall': time.time(),
                    }
                )
            )
        )
        return True
