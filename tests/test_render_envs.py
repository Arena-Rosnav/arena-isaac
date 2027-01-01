from __future__ import annotations

import math

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from isaac_utils.utils.render_only import MAX_STEP_S, WORLD, clock_step, env_of, missing_scans, next_due, next_moment, next_packet, packet_env, shown_at


def _packet(parent: str, child: str) -> TFMessage:
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = parent, child
    return TFMessage(transforms=[transform])


def test_a_packet_belongs_to_the_env_of_its_first_prim() -> None:
    assert packet_env(_packet(WORLD, 'env_1/Robots/r')) == 'env_1'
    assert packet_env(_packet('env_2/Robots/r', 'base_link')) == 'env_2'


def test_a_sensor_prim_belongs_to_the_env_it_is_spawned_under() -> None:
    assert env_of('/World/env_1/Robots/r/base_link/camera') == 'env_1'


def test_a_moment_finds_the_packet_shown_while_the_clock_passed_it() -> None:
    key = (None, 'env_1')
    updates = [(0.0, 0.1, {key: Time(sec=1)}), (0.1, 0.2, {key: Time(sec=2)}), (0.2, 0.2, {key: Time(sec=2)})]
    assert shown_at(updates, 0.1, key) == Time(sec=1)
    assert shown_at(updates, 0.15, key) == Time(sec=2)
    assert shown_at(updates, 0.2, key) == Time(sec=2)
    assert shown_at(updates, 0.3, key) is None
    assert shown_at(updates, 0.1, (None, 'env_2')) is None


def test_the_clock_follows_the_packet_that_moved_furthest() -> None:
    assert clock_step(5.004, [(0.02, 7.02), (0.1, 3.1)], 0.004) == pytest.approx(0.1)


def test_the_clock_stands_without_a_moving_packet() -> None:
    assert clock_step(5.0, [], 0.004) == 0.0


def test_a_long_gap_moves_the_clock_by_less_than_one_frame_takes() -> None:
    assert clock_step(5.0, [(7.0, 30.0)], 0.004) < MAX_STEP_S


@pytest.mark.parametrize('advance', [0.02, 0.04, 0.1])
def test_the_clock_gets_in_step_with_the_stamps_and_stays_there(advance: float) -> None:
    clock, stamp = 3.052, 44.2
    for _ in range(50):
        stamp += advance
        step = clock_step(clock, [(advance, stamp)], 0.004)
        assert step > 0.0
        clock += step
        assert math.remainder(clock - stamp, 0.1) == pytest.approx(0.004, abs=1e-6)
    assert step == pytest.approx(advance)


def _sent(stamps: list[float], period: float) -> list[float]:
    due, sent = None, []
    for now in stamps:
        after = next_due(now, now if due is None else due, period, period / 2)
        if after is not None:
            due = after
            sent.append(now)
    return sent


def test_scans_that_wander_by_a_frame_all_go_out() -> None:
    stamps = [0.0, 0.1, 0.18, 0.3, 0.42, 0.5]
    assert _sent(stamps, 0.1) == stamps


def test_scans_that_come_too_often_go_out_at_their_rate() -> None:
    assert len(_sent([i * 0.04 for i in range(250)], 0.1)) == pytest.approx(100, abs=1)


def test_scans_go_on_after_the_clock_jumps() -> None:
    assert _sent([0.0, 0.1, 50.0, 50.1, 2.0, 2.1], 0.1) == [0.0, 0.1, 50.0, 50.1, 2.0, 2.1]


def test_a_scan_is_missing_once_the_one_after_the_last_is_complete() -> None:
    started, periods = {'a': 15.4, 'b': 15.5}, {'a': 0.1, 'b': 0.1}
    assert missing_scans(started, periods, 15.652) == ['a']
    assert missing_scans(started, periods, 15.552) == []


def test_a_lidar_without_a_scan_yet_is_not_waited_for() -> None:
    assert missing_scans({}, {'a': 0.1}, 50.0) == []


def test_the_packets_of_one_moment_are_drawn_together_in_any_order() -> None:
    due = {'env_0': 1.1, 'env_1': 1.1}
    assert next_moment([('env_0', 1.1), ('env_1', 1.1)], due) == ([0, 1], [])
    assert next_moment([('env_1', 1.1), ('env_1', 1.2), ('env_0', 1.1)], due) == ([0, 2], [])


def test_an_env_whose_packet_is_due_is_waited_for() -> None:
    assert next_moment([('env_0', 1.1)], {'env_0': 1.1, 'env_1': 1.1}) == ([0], ['env_1'])


def test_an_env_that_already_sent_a_later_packet_is_not_waited_for() -> None:
    assert next_moment([('env_0', 1.1), ('env_1', 1.2)], {'env_0': 1.1, 'env_1': 1.1}) == ([0], [])


def test_an_env_with_a_longer_period_is_waited_for_only_when_due() -> None:
    assert next_moment([('env_0', 1.04)], {'env_1': 1.1}) == ([0], [])


def test_the_next_packet_is_expected_by_the_longest_recent_step() -> None:
    assert next_packet([1.0, 1.04, 1.06]) == pytest.approx(1.1)
    assert next_packet([1.0]) is None
