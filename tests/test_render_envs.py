from __future__ import annotations

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from isaac_utils.utils.render_only import WORLD, env_of, packet_env, shown_before_latest


def _packet(parent: str, child: str) -> TFMessage:
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = parent, child
    return TFMessage(transforms=[transform])


def test_a_packet_belongs_to_the_env_of_its_first_prim() -> None:
    assert packet_env(_packet(WORLD, 'env_1/Robots/r')) == 'env_1'
    assert packet_env(_packet('env_2/Robots/r', 'base_link')) == 'env_2'


def test_a_sensor_prim_belongs_to_the_env_it_is_spawned_under() -> None:
    assert env_of('/World/env_1/Robots/r/base_link/camera') == 'env_1'


def test_a_scan_takes_the_packet_shown_one_update_before_the_latest() -> None:
    key = (None, 'env_1')
    updates = [(0.0, 0.1, {key: Time(sec=1)}), (0.1, 0.2, {key: Time(sec=2)})]
    assert shown_before_latest(updates, key) == Time(sec=1)
    assert shown_before_latest(updates[:1], key) is None
    assert shown_before_latest(updates, (None, 'env_2')) is None
