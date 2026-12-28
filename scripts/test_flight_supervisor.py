"""Exercise the real watchdog methods with a fake clock and no ROS graph."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import flight_supervisor as module


@pytest.fixture
def supervisor(monkeypatch):
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    guard = SimpleNamespace(armed=True, armed_since=80., arm_grace_s=6.,
                            phase_budgets={}, phase_since=None, current_phase=None,
                            phase_stuck_s=180., timeout_s=10., repeat_s=3.,
                            last_heartbeat=90., last_land_sent=0.,
                            command_pub=Mock(), get_logger=Mock())
    guard._send_land = lambda reason: module.FlightSupervisor._send_land(guard, reason)
    return guard, clock


def test_heartbeat_expiry_publishes_then_rate_limits(supervisor):
    guard, clock = supervisor
    for stamp, count in [(100., 0), (101., 1), (102., 1), (104., 2)]:
        clock.now = stamp
        module.FlightSupervisor._tick(guard)
        assert guard.command_pub.publish.call_count == count
    assert guard.command_pub.publish.call_args.args[0].data == 'land_fast'
    guard.armed = False
    clock.now = 110.
    module.FlightSupervisor._tick(guard)
    assert guard.command_pub.publish.call_count == 2


def test_grace_and_missing_first_heartbeat(supervisor):
    guard, clock = supervisor
    guard.armed_since = guard.last_heartbeat = None
    for stamp, count in [(100., 0), (103., 0), (107., 0), (111., 1)]:
        clock.now = stamp
        module.FlightSupervisor._tick(guard)
        assert guard.command_pub.publish.call_count == count


def test_stuck_phase_and_heartbeat_share_publisher_limit(supervisor):
    guard, clock = supervisor
    guard.phase_since = 10.
    guard.phase_stuck_s = 60.
    module.FlightSupervisor._tick(guard)
    guard.phase_since = 100.
    clock.now = 101.
    module.FlightSupervisor._tick(guard)
    assert guard.command_pub.publish.call_count == 1
