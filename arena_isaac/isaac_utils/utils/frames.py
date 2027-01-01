from pxr import Usd, UsdGeom, UsdPhysics


def link(robot: Usd.Prim, name: str) -> Usd.Prim | None:
    """The first prim named `name` under `robot`."""
    return next((prim for prim in Usd.PrimRange(robot) if prim.GetName() == name), None)


def relative_pose(frame: Usd.Prim, prim: Usd.Prim) -> tuple[list[float], list[float]]:
    """Current pose of `prim` in the frame of `frame`, translation and xyzw quaternion."""
    cache = UsdGeom.XformCache()
    pose = cache.GetLocalToWorldTransform(prim) * cache.GetLocalToWorldTransform(frame).GetInverse()
    quat = pose.RemoveScaleShear().ExtractRotationQuat()
    return list(pose.ExtractTranslation()), [*quat.GetImaginary(), quat.GetReal()]


def moving_body(robot: Usd.Prim, prim: Usd.Prim) -> Usd.Prim | None:
    """The robot's root body when physics moves neither `prim` nor a parent of it, else None."""
    bodies = [body for body in Usd.PrimRange(robot) if body.HasAPI(UsdPhysics.RigidBodyAPI) and UsdPhysics.RigidBodyAPI(body).GetRigidBodyEnabledAttr().Get() is not False]
    if not bodies or any(prim.GetPath().HasPrefix(body.GetPath()) for body in bodies):
        return None
    return next((body for body in bodies if body.HasAPI(UsdPhysics.ArticulationRootAPI)), bodies[0])
