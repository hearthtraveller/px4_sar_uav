"""No ROS graph. Exercise the bridge with a simulated clock and mock telemetry."""
from types import SimpleNamespace
from unittest.mock import Mock

from px4_interface import offboard_bridge as bridge


def test_supervisor_retry_preserves_descent_deadline(monkeypatch):
    timer = SimpleNamespace(now=100.)
    monkeypatch.setattr(bridge, 'time', SimpleNamespace(monotonic=lambda: timer.now))
    state = SimpleNamespace(z_valid=True, z=-2.0)
    node = SimpleNamespace(_monitor=SimpleNamespace(snapshot=lambda: state),
                           _land_descend_speed=0.5, _land_margin_s=2.,
                           _landing_started_at=None, get_logger=Mock(),
                           _send_vehicle_command=Mock())
    bridge.OffboardBridge._start_fast_land(node)
    timer.now = 103.
    state.z = -1.2
    bridge.OffboardBridge._start_fast_land(node)
    assert node._landing_started_at == 100.
    assert node._landing_duration_s == 6.
    assert bridge.OffboardBridge._update_fast_land(node)
    assert not node._send_vehicle_command.called
    timer.now = 106.
    assert not bridge.OffboardBridge._update_fast_land(node)
    assert node._send_vehicle_command.call_count == 1
    assert node._landing_started_at is None
