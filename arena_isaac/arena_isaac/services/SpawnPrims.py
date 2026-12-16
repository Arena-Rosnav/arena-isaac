import carb
import numpy as np
from isaacsim_msgs.msg import Prim
from isaacsim_msgs.srv import SpawnPrims
from pxr import Usd, UsdGeom, UsdPhysics

from arena_isaac.dynamic_prims import dynamic_prims
from isaac_utils.utils import geom, light, prim
from isaac_utils.utils.path import world_path

from .utils import Service, on_exception


def _make_dynamic(root: Usd.Prim, mass: float) -> None:
    for child in Usd.PrimRange(root):
        if not child.IsA(UsdGeom.Mesh):
            continue
        UsdPhysics.CollisionAPI.Apply(child)
        approximation = UsdPhysics.MeshCollisionAPI.Apply(child).CreateApproximationAttr()
        if approximation.Get() in (None, UsdPhysics.Tokens.none):
            approximation.Set(UsdPhysics.Tokens.convexHull)
    UsdPhysics.RigidBodyAPI.Apply(root).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(root).CreateMassAttr(mass)


@on_exception(False)
def prim_importer(prim_msg: Prim) -> bool:
    name = prim_msg.name
    if prim_msg.dynamic and prim_msg.mass <= 0.0:
        carb.log_error(f"arena: dynamic prim {name} not spawned, mass {prim_msg.mass} is not positive")
        return False
    if not prim_msg.dynamic and not prim_msg.is_static:
        carb.log_warn(f"arena: prim {name} not spawned, USD models cannot be kinematic movers")
        return False
    usd_path = prim_msg.usd_path
    spawned = prim.create_prim_safe(
        prim_path=world_path(name),
        position=np.array(geom.Translation.parse(prim_msg.pose.position).tuple()),
        orientation=np.array(geom.Rotation.parse(prim_msg.pose.orientation).quat()),
        usd_path=usd_path,
        scale=np.array([prim_msg.scale.x, prim_msg.scale.y, prim_msg.scale.z]),
    )
    if spawned and prim.sanitize_asset(spawned):
        # asset brings its own lights, drop the fallback dome
        light.release_default()
    if spawned:
        light.demote_emission(spawned)
        light.bind_glow()
    if spawned and prim_msg.dynamic:
        _make_dynamic(spawned, prim_msg.mass)
        dynamic_prims.add(world_path(name), name)

    return True


def spawn_prims_callback(request: SpawnPrims.Request, response: SpawnPrims.Response) -> SpawnPrims.Response:
    response.ret = list(map(prim_importer, request.prims))
    return response


spawn_prims_service = Service(srv_type=SpawnPrims, srv_name='isaac/SpawnPrims', callback=spawn_prims_callback)


__all__ = ['spawn_prims_service']
