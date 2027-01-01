import abc
import os
from collections.abc import Sequence

import omni.usd
from pxr import Gf, Usd, UsdPhysics

from isaac_utils.utils import frames
from isaac_utils.utils.geom import Rotation, Translation


def monotonic_sensor_time(render_product_path: str) -> None:
    """RTX writer pipelines stamp from a per-render-product sim-time node that
    resets on timeline stop, which would rewind sensor stamps behind /clock and
    tf across newton stop-cycles."""
    import omni.syntheticdata

    omni.syntheticdata.SyntheticData.Get().set_node_attributes('IsaacReadSimulationTime', {'inputs:resetOnStop': False}, render_product_path)


def join_topic(base_topic: str, *parts: str) -> str:
    """Join relative topic segments onto base_topic, stripping any leading '/'.

    URDF-authored topics carry a Gazebo-side namespace prefix that expands
    empty under Isaac, so parts may arrive absolute (e.g. '/scan'); strip
    them so they nest under base_topic instead of discarding it.
    """
    return os.path.join(base_topic, *(part.lstrip('/') for part in parts))


def resolve_link_prim(robot_root: str, link_name: str, *, require_rigid_body: bool = False) -> str:
    """Resolve a URDF link name to its prim path within the robot subtree.

    The URDF importer nests links under `<robot_root>/Geometry/...`, so a flat
    `<robot_root>/<link_name>` no longer exists. Returns the first prim named
    `link_name` under the robot. When `require_rigid_body` is set (sensors that
    must attach to a physics body), a named link without RigidBodyAPI falls back
    to its nearest rigid-body ancestor, then the first rigid body in the tree.
    Falls back to the flat join when nothing matches.
    """
    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(robot_root) if stage is not None else None
    if root is not None and root.IsValid():
        named = next((p for p in Usd.PrimRange(root) if p.GetName() == link_name), None)
        if named is not None:
            if not require_rigid_body or named.HasAPI(UsdPhysics.RigidBodyAPI):
                return str(named.GetPath())
            ancestor = named.GetParent()
            while ancestor is not None and ancestor.IsValid() and str(ancestor.GetPath()) != robot_root:
                if ancestor.HasAPI(UsdPhysics.RigidBodyAPI):
                    return str(ancestor.GetPath())
                ancestor = ancestor.GetParent()
        if require_rigid_body:
            body = next((p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)), None)
            if body is not None:
                return str(body.GetPath())
    return os.path.join(robot_root, link_name)


def mount(robot_root: str, link_name: str, translation: Translation, rotation: Rotation) -> tuple[str, Translation, Rotation]:
    """Prim a sensor of link `link_name` hangs on so that it moves with the robot, and its pose there."""
    path = resolve_link_prim(robot_root, link_name) if link_name else robot_root
    stage = omni.usd.get_context().get_stage()
    link = stage.GetPrimAtPath(path)
    body = frames.moving_body(stage.GetPrimAtPath(robot_root), link) if link.IsValid() else None
    if body is None:
        return path, translation, rotation
    offset, (x, y, z, w) = frames.relative_pose(body, link)
    pose = Gf.Matrix4d().SetTransform(Gf.Rotation(rotation.Quatd()), translation.Vec3d()) * Gf.Matrix4d().SetTransform(Gf.Rotation(Gf.Quatd(w, x, y, z)), Gf.Vec3d(*offset))
    quat = pose.ExtractRotationQuat()
    return str(body.GetPath()), Translation(*pose.ExtractTranslation()), Rotation(w=quat.GetReal(), x=quat.GetImaginary()[0], y=quat.GetImaginary()[1], z=quat.GetImaginary()[2])


class SensorBase(abc.ABC):
    @abc.abstractmethod
    def simulate(self, base_prim: str) -> object: ...

    @abc.abstractmethod
    def publish(self, base_topic: str) -> object: ...

    def paths(self) -> Sequence[str]:
        return ()

    def destroy(self) -> None:
        """Release non-prim resources (writers, render products). Prims handled by caller."""
        return None
