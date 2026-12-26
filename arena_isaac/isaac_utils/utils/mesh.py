"""Create simple meshes at runtime."""

import os

import numpy as np
import omni.kit.commands
from isaacsim.core.experimental.prims import Prim
from pxr import Sdf, UsdGeom, UsdPhysics, Vt

import isaac_utils.utils.geom as geom
from isaac_utils.utils.prim import ensure_path, resolve_prim, stage
from isaac_utils.utils.texture_coordinates import in_meters


def _texture_in_meters(prim_path: str, scale: geom.Scale, underside: bool) -> None:
    """Texture coordinates in meters on a mesh of unit size shown at `scale`."""
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(prim_path))
    points, corners, counts = (np.array(attribute.Get()) for attribute in (mesh.GetPointsAttr(), mesh.GetFaceVertexIndicesAttr(), mesh.GetFaceVertexCountsAttr()))
    coordinates = in_meters(points, corners, counts, scale.tuple(), underside)
    primvar = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    primvar.Set(Vt.Vec2fArray.FromNumpy(coordinates.astype(np.float32)))


def create_mesh(
    prim_path: str,
    mesh_type: str,
    *,
    position: geom.Translation | None = None,
    rotation: geom.Rotation | None = None,
    scale: geom.Scale | None = None,
    collide: bool = True,
    underside: bool = False,
    **kwargs: object,
):
    """Create a mesh prim of the given type, its texture coordinates in meters when scaled, laid out for a view from below with `underside`."""

    ensure_path(os.path.dirname(prim_path))
    omni.kit.commands.execute("CreateMeshPrimWithDefaultXform", prim_type=mesh_type, prim_path=prim_path, select_new_prim=False, **kwargs)
    if collide:
        prim = resolve_prim(prim_path)
        if prim is not None:
            Prim.ensure_api(prim.prims, UsdPhysics.CollisionAPI)
    if position is not None:
        geom.move(
            prim_path,
            translation=position,
        )
    if rotation is not None:
        geom.move(
            prim_path,
            rotation=rotation,
        )
    if scale is not None:
        geom.rescale(
            prim_path,
            scale=scale,
        )
        _texture_in_meters(prim_path, scale, underside)


def create_cube(
    prim_path: str,
    *,
    position: geom.Translation | None = None,
    rotation: geom.Rotation | None = None,
    scale: geom.Scale | None = None,
    collide: bool = True,
    underside: bool = False,
    **kwargs: object,
) -> None:
    """Create a cube mesh prim."""

    return create_mesh(
        prim_path,
        "Cube",
        position=position,
        rotation=rotation,
        scale=scale,
        collide=collide,
        underside=underside,
        **kwargs,
    )


def create_plane(
    prim_path: str,
    *,
    position: geom.Translation | None = None,
    rotation: geom.Rotation | None = None,
    scale: geom.Scale | None = None,
    collide: bool = True,
    underside: bool = False,
    **kwargs: object,
) -> None:
    """Create a plane mesh prim."""

    return create_mesh(
        prim_path,
        "Plane",
        position=position,
        rotation=rotation,
        scale=scale,
        collide=collide,
        underside=underside,
        **kwargs,
    )
