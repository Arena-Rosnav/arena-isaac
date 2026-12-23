import numpy as np
from arena_people_msgs.msg import Pedestrian, PedestrianFrame
from arena_people_msgs.srv import UpdatePedestrians
from peds import runtime

from .utils import Service, Subscription, on_exception


@on_exception(UpdatePedestrians.Response.NOT_FOUND)
def update_pedestrian(pedestrian: Pedestrian, stamp_sec: float) -> int:
    found = runtime.update(
        pedestrian.name,
        (pedestrian.pose.position.x, pedestrian.pose.position.y, pedestrian.pose.position.z),
        (pedestrian.pose.orientation.x, pedestrian.pose.orientation.y, pedestrian.pose.orientation.z, pedestrian.pose.orientation.w),
        (pedestrian.twist.linear.x, pedestrian.twist.linear.y),
        pedestrian.animation_state,
        list(pedestrian.body.joints),
        [(float(x), float(y), float(z), float(w)) for x, y, z, w in np.frombuffer(pedestrian.body.rotations, dtype=np.float32).reshape(-1, 4).tolist()],
        (pedestrian.body.root_offset.x, pedestrian.body.root_offset.y, pedestrian.body.root_offset.z),
        list(pedestrian.joint_state.name),
        list(pedestrian.joint_state.position),
        stamp_sec,
    )
    return UpdatePedestrians.Response.SUCCESS if found else UpdatePedestrians.Response.NOT_FOUND


def update_pedestrians_callback(request: UpdatePedestrians.Request, response: UpdatePedestrians.Response) -> UpdatePedestrians.Response:
    stamp_sec = request.stamp.sec + request.stamp.nanosec * 1e-9
    response.results = [update_pedestrian(pedestrian, stamp_sec) for pedestrian in request.pedestrians]
    return response


def update_pedestrians_msg(msg: PedestrianFrame) -> None:
    """Topic-borne variant: latest-wins state stream, no per-ped results."""
    stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    count = len(msg.name)
    position = np.frombuffer(msg.position, dtype=np.float64).reshape(count, 3)
    orientation = np.frombuffer(msg.orientation, dtype=np.float64).reshape(count, 4)
    linear = np.frombuffer(msg.linear, dtype=np.float64).reshape(count, 3)
    joints = list(msg.joints)
    rotations = np.frombuffer(msg.body_rotations, dtype=np.float32).reshape(count, len(joints), 4)
    posed = ~np.asarray(np.isnan(rotations).any(axis=2))
    root_offset = np.frombuffer(msg.body_root_offset, dtype=np.float32).reshape(count, 3)
    driven_offset = msg.driven_offset
    names = list(msg.name)
    driven_names = list(msg.driven_name)
    driven_positions = list(msg.driven_position)

    @on_exception(False)
    def update_row(i: int) -> bool:
        keep = posed[i]
        return runtime.update(
            names[i],
            tuple(position[i].tolist()),
            tuple(orientation[i].tolist()),
            (float(linear[i, 0]), float(linear[i, 1])),
            msg.animation_state[i],
            [joint for joint, posed_joint in zip(joints, keep, strict=True) if posed_joint],
            [tuple(q) for q in rotations[i][keep].tolist()],
            tuple(root_offset[i].tolist()),
            driven_names[driven_offset[i] : driven_offset[i + 1]],
            driven_positions[driven_offset[i] : driven_offset[i + 1]],
            stamp_sec,
        )

    for i in range(count):
        update_row(i)


update_pedestrians_service = Service(srv_type=UpdatePedestrians, srv_name='isaac/UpdatePedestrians', callback=update_pedestrians_callback)

update_pedestrians_subscription = Subscription(msg_type=PedestrianFrame, topic='isaac/arena_peds', callback=update_pedestrians_msg)

__all__ = ['update_pedestrians_service', 'update_pedestrians_subscription']
