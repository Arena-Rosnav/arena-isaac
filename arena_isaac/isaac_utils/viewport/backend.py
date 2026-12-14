"""Isaac side of the viewport contract: the active viewport camera and entity poses."""

from __future__ import annotations

import math

import carb
import omni.usd
from omni.kit.viewport.utility import get_active_viewport
from omni.physx import get_physx_scene_query_interface
from omni.physx.bindings._physx import OverlapHit, RaycastHit
from pxr import Gf, Usd, UsdGeom, UsdSkel

from isaac_utils.utils import camera as camera_attrs
from isaac_utils.utils.prim import resolve_prim

from .controller import Pose, Quat, Vec3, q_conj, q_mul

# Body (+X forward, +Z up) -> USD camera (-Z forward, +Y up).
_USD_FROM_BODY: Quat = (0.5, 0.5, -0.5, -0.5)


def _to_usd(orientation: Quat) -> Quat:
    return q_mul(orientation, _USD_FROM_BODY)


def _from_usd(orientation: Quat) -> Quat:
    return q_mul(orientation, q_conj(_USD_FROM_BODY))


class EyeBlockers:
    """Scene queries for an eye camera that see every collider but those of skinned characters, the walkers themselves."""

    def __init__(self) -> None:
        self._skinned: dict[str, bool] = {}
        self.last = ""

    def _blocks(self, collision: str) -> bool:
        if collision not in self._skinned:
            prim = omni.usd.get_context().get_stage().GetPrimAtPath(collision)
            while prim.IsValid() and not prim.IsPseudoRoot() and not prim.IsA(UsdSkel.Root):
                prim = prim.GetParent()
            self._skinned[collision] = prim.IsValid() and prim.IsA(UsdSkel.Root)
        if self._skinned[collision]:
            return False
        self.last = collision
        return True

    def raycast(self, origin: Vec3, direction: Vec3, distance: float) -> float | None:
        """Distance to the first blocking collider along a ray, None when it meets none within `distance`."""
        hits: list[float] = []

        def report(hit: RaycastHit) -> bool:
            if self._blocks(hit.collision):
                hits.append(float(hit.distance))
            return True

        get_physx_scene_query_interface().raycast_all(carb.Float3(*origin), carb.Float3(*direction), distance, report)
        return min(hits, default=None)

    def overlaps(self, center: Vec3, radius: float) -> bool:
        """Whether a sphere touches any blocking collider."""
        found: list[bool] = []

        def report(hit: OverlapHit) -> bool:
            if self._blocks(hit.collision):
                found.append(True)
                return False
            return True

        get_physx_scene_query_interface().overlap_sphere(radius, carb.Float3(*center), report, False)
        return bool(found)


def entity_pose(entity: str) -> Pose | None:
    """World pose of a prim, None when the path does not resolve."""
    prim = resolve_prim(entity)
    if prim is None:
        return None
    transform = UsdGeom.Xformable(prim.prims[0]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    translation = transform.ExtractTranslation()
    rotation = transform.RemoveScaleShear().ExtractRotationQuat()
    imaginary = rotation.GetImaginary()
    return Pose(
        (float(translation[0]), float(translation[1]), float(translation[2])),
        (float(rotation.GetReal()), float(imaginary[0]), float(imaginary[1]), float(imaginary[2])),
    )


class CameraBackend:
    """The active viewport camera, resolved lazily so startup order does not matter."""

    def __init__(self) -> None:
        self._camera_path: str | None = None
        self._default_clip_near: float | None = None

    def _resolve(self) -> str | None:
        if self._camera_path is not None:
            return self._camera_path
        viewport = get_active_viewport()
        if viewport is None:
            return None
        self._camera_path = str(viewport.camera_path)
        carb.log_info(f"arena: viewport camera resolved at {self._camera_path}")
        return self._camera_path

    def _usd_camera(self) -> UsdGeom.Camera | None:
        path = self._resolve()
        if path is None:
            return None
        prim = resolve_prim(path)
        return UsdGeom.Camera(prim.prims[0]) if prim is not None else None

    def world_pose(self) -> Pose | None:
        path = self._resolve()
        if path is None:
            return None
        pose = entity_pose(path)
        return Pose(pose.position, _from_usd(pose.orientation)) if pose is not None else None

    def set_world_pose(self, pose: Pose) -> None:
        """Write into the camera's existing xform ops: Fabric mirrors only the ops it populated, a replaced op stack never reaches the renderer."""
        path = self._resolve()
        if path is None:
            return
        prim = resolve_prim(path)
        if prim is None:
            return
        usd_prim = prim.prims[0]
        xform = UsdGeom.Xformable(usd_prim)
        w, x, y, z = _to_usd(pose.orientation)
        local = Gf.Matrix4d().SetTransform(
            Gf.Rotation(Gf.Quatd(w, Gf.Vec3d(x, y, z))),
            Gf.Vec3d(*pose.position),
        )
        # the camera sits at the stage root, but compose out any parent regardless
        parent = xform.ComputeParentToWorldTransform(Usd.TimeCode.Default())
        if parent != Gf.Matrix4d(1.0):
            local = local * parent.GetInverse()
        stage = usd_prim.GetStage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for op in xform.GetOrderedXformOps():
                if op.GetOpType() == UsdGeom.XformOp.TypeTransform:
                    op.Set(local)
                    return
            common = UsdGeom.XformCommonAPI(usd_prim)
            if common:
                z, y, x = local.ExtractRotation().Decompose(Gf.Vec3d.ZAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.XAxis())
                common.SetTranslate(local.ExtractTranslation())
                common.SetRotate(Gf.Vec3f(x, y, z), UsdGeom.XformCommonAPI.RotationOrderXYZ)
                return
            xform.ClearXformOpOrder()
            xform.AddTransformOp().Set(local)

    def set_hfov(self, fov: float) -> None:
        """Set the horizontal field of view in radians, solved into a focal length."""
        camera = self._usd_camera()
        if camera is None:
            return
        camera_attrs.set_hfov(camera, fov)

    def set_clip_near(self, clip_near: float) -> None:
        """Set the near clip distance in m, a negative value restores the camera's own."""
        camera = self._usd_camera()
        if camera is None:
            return
        attr = camera.GetClippingRangeAttr()
        near, far = attr.Get()
        if self._default_clip_near is None:
            self._default_clip_near = float(near)
        stage = camera.GetPrim().GetStage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            attr.Set(Gf.Vec2f(clip_near if clip_near > 0.0 else self._default_clip_near, far))

    def hfov(self) -> float | None:
        """The horizontal field of view in radians, None without a camera."""
        camera = self._usd_camera()
        if camera is None:
            return None
        return 2.0 * math.atan(float(camera.GetHorizontalApertureAttr().Get()) / (2.0 * float(camera.GetFocalLengthAttr().Get())))

    def set_projection(self, projection: str) -> None:
        camera = self._usd_camera()
        if camera is None:
            return
        camera.GetProjectionAttr().Set(projection)
