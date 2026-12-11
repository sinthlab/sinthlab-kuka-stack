"""The stand-ins the tests drive things with offer only what the real objects have (their own controls, for the
test to call, are private): a method the real one lost or renamed would otherwise keep a test passing (testkit.py).

    python3 -m pytest sinthlab_bringup/test/test_testkit.py
"""
import pytest

import test_chain_reach
import test_forage
import test_free_reach
import test_rule_schedule
import testkit as kit
from sinthlab_bringup.actions.admittance_move import AdmittanceMoveAction

ARMS = (kit.FakeArm, test_chain_reach.FakeArm, test_forage.FakeArm, test_free_reach.FakeArm, test_rule_schedule.FreeArm)


@pytest.mark.parametrize("arm", ARMS, ids=lambda a: f"{a.__module__}.{a.__name__}")
def test_a_fake_arm_offers_only_what_the_admittance_has(arm):
    offered = {n for n, v in vars(arm).items() if callable(v) and not n.startswith("_")}
    assert offered - set(dir(AdmittanceMoveAction)) == set()


def test_node_of_has_what_the_code_sets_and_nothing_else():
    class Thing:
        def __init__(self):
            self.a, self.b = 1, 2
            self.c: int = 3

        def go(self):
            self.d = self.a == 1

    node = kit.node_of(Thing)
    for name in ("a", "b", "c", "d", "go", "get_logger"):
        getattr(node, name)
    with pytest.raises(AttributeError):
        node.e.assert_not_called()
