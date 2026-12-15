import math

import carb
import numpy as np
from isaacsim_msgs.msg import Wall
from isaacsim_msgs.srv import SpawnWalls
from pxr import Sdf, UsdGeom, UsdPhysics

from arena_isaac.dynamic_prims import dynamic_prims
from arena_isaac.moving import moving_boxes
from isaac_utils.utils.geom import Rotation, Scale, Translation
from isaac_utils.utils.material import Material, PhysicsParams
from isaac_utils.utils.mesh import create_cube
from isaac_utils.utils.path import world_path
from isaac_utils.utils.prim import stage

from .utils import Service, on_exception


@on_exception(False)
def wall_spawner(wall: Wall) -> bool:

    if wall.dynamic and wall.mass <= 0.0:
        carb.log_error(f"arena: dynamic cube {wall.name} not spawned, mass {wall.mass} is not positive")
        return False

    prim_path = world_path(wall.name)
    solid = wall.solid or wall.dynamic
    thickness = wall.thickness

    start = Translation.parse(wall.start).Vec3d()
    end = Translation.parse(wall.end).Vec3d()
    vector_ab = end - start

    center = (start + end) / 2

    length = float(np.linalg.norm(vector_ab[:2]))
    angle = math.atan2(vector_ab[1], vector_ab[0])
    # print("wall angle", angle)

    position = Translation(*center)
    rotation = Rotation.parse([0, 0, angle])
    velocity = (wall.velocity.x, wall.velocity.y, wall.velocity.z)

    # create wall
    create_cube(
        prim_path=prim_path,
        position=position,
        scale=Scale(length, thickness, end[2] - start[2]),
        rotation=rotation,
        collide=solid,
    )

    if material := Material.from_msg(wall.material):
        material.bind_to(prim_path)

    if solid:
        Material.physics(
            parent_prim_path=world_path(),
            key='ground_default',
            params=PhysicsParams(
                static_friction=1.0,
                dynamic_friction=1.0,
                restitution=0.0,
                combine_mode='min',
            ),
        ).bind_to(prim_path)

    primvars = UsdGeom.PrimvarsAPI(stage.GetPrimAtPath(prim_path))
    if not wall.visible:
        primvars.CreatePrimvar('hideForCamera', Sdf.ValueTypeNames.Bool).Set(True)
    if not wall.shadows:
        primvars.CreatePrimvar('doNotCastShadows', Sdf.ValueTypeNames.Bool).Set(True)

    if wall.dynamic:
        prim = stage.GetPrimAtPath(prim_path)
        UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(False)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(wall.mass)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
        dynamic_prims.add(prim_path, wall.name)
    elif not wall.is_static:
        prim = stage.GetPrimAtPath(prim_path)
        UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
        moving_boxes.add(prim_path, position.tuple(), rotation.quat(), velocity)

    return True


def spawn_walls_callback(request: SpawnWalls.Request, response: SpawnWalls.Response) -> SpawnWalls.Response:
    response.ret = list(map(wall_spawner, request.walls))
    return response


spawn_walls_service = Service(srv_type=SpawnWalls, srv_name='isaac/SpawnWalls', callback=spawn_walls_callback)

__all__ = ['spawn_walls_service']
