import omni.graph.core as og
import omni.usd

from isaac_utils.graphs import Graph, physics_engine
from isaac_utils.graphs.transform import base_pose, base_twist
from isaac_utils.utils import map_offsets

GRAPH = 'odom_publisher'
_MAP_NODE = 'publish_odom_static'


def odom(
    graph_path: str,
    prim_path: str,
    offset_translation: list[float],
    offset_orientation: list[float],
    base_frame_id: str = 'base_link',
    odom_frame_id: str = 'odom',
    map_frame_id: str = 'map',
    odom_topic: str = '',
) -> bool:
    """Action graph publishing nav2 odometry. `prim_path` is a tracked rigid body
    fixed to the base; the offset is the base frame's pose in that body (xyzw).
    Publishes the base pose (body composed with the offset) on odom->base, map->odom
    zero until set_map_translation. `odom_topic` empty skips the nav_msgs/Odometry topic."""

    controller = og.Controller()
    map_offsets.register(graph_path.rsplit('/', 1)[0], base_frame_id, odom_frame_id)

    graph = Graph(graph_path)

    newton = physics_engine() == 'newton'

    tick, tick_out = graph.exchange_tick()
    read_simulation_time = graph.node('read_simulation_time', 'isaacsim.core.nodes.IsaacReadSimulationTime')
    read_simulation_time.attribute('resetOnStop', False)
    base = base_pose(graph, 'base_link_pose', offset_translation, offset_orientation, body_is_matrix=not newton)
    publish_map = graph.node(_MAP_NODE, 'isaacsim.ros2.bridge.ROS2PublishTransformTree')
    publish_odom = graph.node('publish_odom', 'isaacsim.ros2.bridge.ROS2PublishTransformTree')

    publish_map.attribute('mode', 'Manual')
    publish_odom.attribute('mode', 'Manual')

    tick.connect(tick_out, base, 'execIn')
    tick.connect(tick_out, publish_map, 'execIn')
    base.connect('execOut', publish_odom, 'execIn')
    read_simulation_time.connect('simulationTime', publish_odom, 'timeStamp')
    read_simulation_time.connect('simulationTime', publish_map, 'timeStamp')

    # the usd body matrix is the live pose source under physx
    get_transform = graph.node('get_transform', 'omni.graph.nodes.GetPrimLocalToWorldTransform')
    get_transform.attribute('primPath', prim_path)
    get_transform.connect('localToWorldTransform', base, 'body_matrix')

    if newton:
        # newton syncs body poses to fabric only, usd xforms keep their spawn
        # values, so the live body pose must come from the fabric world matrix
        read_world_pose = graph.node('read_world_pose', 'isaacsim.core.nodes.IsaacReadWorldPose')
        read_world_pose.attribute('prim', prim_path)
        read_world_pose.connect('translation', base, 'body_translation')
        read_world_pose.connect('orientation', base, 'body_orientation')

    publish_odom.attribute('manualParentFrameId', odom_frame_id)
    publish_odom.attribute('manualChildFrameId', base_frame_id)
    base.connect('translation', publish_odom, 'manualTranslation')
    base.connect('quaternion', publish_odom, 'manualRotation')

    publish_map.attribute('manualParentFrameId', map_frame_id)
    publish_map.attribute('manualChildFrameId', odom_frame_id)
    publish_map.attribute('manualTranslation', [0.0, 0.0, 0.0])
    publish_map.attribute('manualRotation', [0.0, 0.0, 0.0, 1.0])

    if odom_topic:
        publish_odom_topic = graph.node('publish_odom_topic', 'isaacsim.ros2.bridge.ROS2PublishOdometry')
        twist = base_twist(graph, 'base_link_twist')
        base.connect('execOut', twist, 'execIn')
        base.connect('translation', twist, 'translation')
        base.connect('quaternion', twist, 'quaternion')
        read_simulation_time.connect('simulationTime', twist, 'time')
        twist.connect('execOut', publish_odom_topic, 'execIn')
        twist.connect('linear', publish_odom_topic, 'linearVelocity')
        twist.connect('angular', publish_odom_topic, 'angularVelocity')
        publish_odom_topic.attribute('publishRawVelocities', True)
        read_simulation_time.connect('simulationTime', publish_odom_topic, 'timeStamp')
        publish_odom_topic.attribute('topicName', odom_topic)
        publish_odom_topic.attribute('odomFrameId', odom_frame_id)
        publish_odom_topic.attribute('chassisFrameId', base_frame_id)
        base.connect('translation', publish_odom_topic, 'position')
        base.connect('quaternion', publish_odom_topic, 'orientation')

    graph.load_extensions()
    return graph.execute(controller)


def set_map_translation(robot_prim: str, translation: tuple[float, float, float]) -> bool:
    """Set the map -> odom translation the odom graph of `robot_prim` publishes, False when it has none."""
    node = f'{robot_prim}/{GRAPH}/{_MAP_NODE}'
    if not omni.usd.get_context().get_stage().GetPrimAtPath(node).IsValid():
        return False
    og.Controller.attribute(f'{node}.inputs:manualTranslation').set(list(translation))
    map_offsets.set_translation(robot_prim, translation)
    return True
