"""The archived Apple Pluck's and fixed maze's ForceReleaseWaiter (from test_trial_guards.py). Not run: CI collects
sinthlab_bringup/test only, and the stand-ins it needs (test_centre_out_monitor) live there."""
from types import SimpleNamespace
from unittest.mock import Mock

import test_centre_out_monitor as stubs


def test_release_requires_continuous_post_outcome_samples(monkeypatch):
    import geometry_msgs.msg as msg
    monkeypatch.setattr(msg, "WrenchStamped", object, raising=False)
    from sinthlab_bringup.actions import force_release_waiter as release
    node = stubs.FakeNode({"update_rate": 100, "release_force_threshold_newton": 3,
                           "release_duration_sec": 1, "debug_log_enabled": False, "debug_log_rate_hz": 0})
    node.create_subscription = Mock()
    done = Mock()
    waiter = release.ForceReleaseWaiter(node, on_complete=done)
    def sample(t, x=0):
        monkeypatch.setattr(release.time, "monotonic", lambda: t)
        waiter._on_wrench(SimpleNamespace(wrench=SimpleNamespace(force=SimpleNamespace(x=x, y=0, z=0))))
    sample(0)
    waiter.start()
    sample(1)
    sample(3)  # stale low reading cannot count the gap
    for i in range(1, 96):
        sample(3 + i / 100)
    sample(3.96, 5)  # grasp breaks the low interval
    for i in range(100):
        sample(4 + i / 100)
    done.assert_not_called()
    sample(5)
    sample(5.01)
    done.assert_called_once()
