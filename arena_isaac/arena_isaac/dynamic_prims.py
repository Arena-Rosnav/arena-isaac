"""Dynamic rigid bodies whose world poses are published on /isaac/object_poses."""

from __future__ import annotations

from collections.abc import Callable

import carb
import numpy as np
import omni.physics.tensors
import omni.usd
from geometry_msgs.msg import TransformStamped
from rclpy.publisher import Publisher
from tf2_msgs.msg import TFMessage

from arena_isaac import run_after_tick_queue

_RETRY_STEPS = 60
_MIN_PERIOD = 0.03
_MAX_PERIOD = 1.0
_MOVED = 1e-4
_QUAT_DOT = 1.0 - 1e-7


class DynamicPrims:
    """Registry of dynamic prims plus the rigid body view that reads their poses."""

    def __init__(self) -> None:
        self.publisher: Publisher | None = None
        self.clock: Callable[[], float | None] = lambda: None
        self._names: dict[str, str] = {}
        self._revision = 0
        self._sim_view: omni.physics.tensors.SimulationView | None = None
        self._view: omni.physics.tensors.RigidBodyView | None = None
        self._paths: tuple[str, ...] = ()
        self._built = -1
        self._warned = -1
        self._cooldown = 0
        self._rebuild_queued = False
        self._time = 0.0
        self._sent: dict[str, tuple[np.ndarray, np.ndarray, float]] = {}

    def add(self, path: str, name: str) -> None:
        self._names[path] = name
        self._revision += 1

    def forget_under(self, path: str) -> None:
        prefix = f'{path.rstrip("/")}/'
        gone = [key for key in self._names if key == path or key.startswith(prefix)]
        for key in gone:
            del self._names[key]
            self._sent.pop(key, None)
        if gone:
            self._revision += 1

    def tick(self, dt: float) -> None:
        self._time += float(dt)
        if not self._names:
            return
        view = self._live_view()
        if view is not None and self.publisher is not None:
            try:
                self._publish(view.get_transforms())
            except Exception as error:
                carb.log_warn(f"arena: dynamic prim poses not read: {error}")
                self._view = None
        if self._rebuild_queued or (self._live_view() is not None and self._built == self._revision and len(self._paths) == len(self._names)):
            return
        if self._cooldown > 0:
            self._cooldown -= 1
            return
        self._rebuild_queued = True
        run_after_tick_queue.put(self._rebuild)

    def _live_view(self) -> omni.physics.tensors.RigidBodyView | None:
        if self._sim_view is None or not self._sim_view.is_valid:
            return None
        return self._view

    def _publish(self, transforms: np.ndarray) -> None:
        clock = self.clock()
        publisher = self.publisher
        if clock is None or publisher is None:
            return
        sec, nanosec = divmod(round(clock * 1e9), 1_000_000_000)
        stamped_transforms: list[TransformStamped] = []
        for path, row in zip(self._paths, transforms, strict=True):
            name = self._names.get(path)
            if name is None:
                continue
            position, orientation = row[:3].copy(), row[3:7].copy()
            last = self._sent.get(path)
            if last is not None:
                elapsed = self._time - last[2]
                moved = np.linalg.norm(position - last[0]) > _MOVED or abs(float(np.dot(orientation, last[1]))) < _QUAT_DOT
                if elapsed < _MIN_PERIOD or (not moved and elapsed < _MAX_PERIOD):
                    continue
            self._sent[path] = (position, orientation, self._time)
            stamped = TransformStamped()
            stamped.header.stamp.sec = sec
            stamped.header.stamp.nanosec = nanosec
            stamped.header.frame_id = 'world'
            stamped.child_frame_id = name
            stamped.transform.translation.x, stamped.transform.translation.y, stamped.transform.translation.z = map(float, position)
            stamped.transform.rotation.x, stamped.transform.rotation.y, stamped.transform.rotation.z, stamped.transform.rotation.w = map(float, orientation)
            stamped_transforms.append(stamped)
        if stamped_transforms:
            publisher.publish(TFMessage(transforms=stamped_transforms))

    def _rebuild(self) -> None:
        self._rebuild_queued = False
        self._view = None
        self._paths = ()
        if not self._names:
            return
        revision = self._revision
        try:
            sim_view = self._sim_view
            if sim_view is None or not sim_view.is_valid:
                sim_view = self._sim_view = omni.physics.tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id())
            view = sim_view.create_rigid_body_view(list(self._names))
            if view is None or not view.check():
                raise RuntimeError("rigid body view is not valid")
            paths = tuple(view.prim_paths)
        except Exception as error:
            self._cooldown = _RETRY_STEPS
            if self._warned != revision:
                self._warned = revision
                carb.log_warn(f"arena: dynamic prims have no rigid body view yet: {error}")
            return
        self._view, self._paths, self._built = view, paths, revision
        if len(paths) != len(self._names):
            self._cooldown = _RETRY_STEPS


dynamic_prims = DynamicPrims()

__all__ = ['DynamicPrims', 'dynamic_prims']
