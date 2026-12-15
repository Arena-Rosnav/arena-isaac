import omni.kit.commands as commands
import omni.usd
from isaacsim_msgs.srv import ResetWorld

from arena_isaac.dynamic_prims import dynamic_prims
from arena_isaac.moving import moving_boxes
from isaac_utils.utils import map_offsets, weld
from isaac_utils.utils.path import world_path
from isaac_utils.utils.prim import resolve_paths

from .utils import Service, on_exception

_ENVIRONMENT_ROOTS = ('Walls', 'Doors', 'Floors', 'Elevators')


@on_exception(False)
def reset_world() -> bool:
    weld.clear()
    stage = omni.usd.get_context().get_stage()
    for name in _ENVIRONMENT_ROOTS:
        root = world_path(name)
        moving_boxes.forget_under(root)
        dynamic_prims.forget_under(root)
        map_offsets.forget_under(root)
        for target in resolve_paths(root):
            commands.execute("DeletePrims", paths=[target])
            stage.RemovePrim(target)
    return True


def reset_world_callback(request: ResetWorld.Request, response: ResetWorld.Response) -> ResetWorld.Response:
    del request
    response.ret = reset_world()
    return response


reset_world_service = Service(
    srv_type=ResetWorld,
    srv_name='isaac/ResetWorld',
    callback=reset_world_callback,
)

__all__ = ['reset_world_service']
