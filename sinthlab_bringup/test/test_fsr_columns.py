"""The force sensor's columns in the trial file (helpers/end_effector.record_row): a stream that stops is written
blank, not as its last sample repeated (review B11), and the age column keeps growing so the gap shows.

    python3 -m pytest sinthlab_bringup/test/test_fsr_columns.py
"""
import math

import pytest

import testkit as kit
from sinthlab_bringup.helpers import end_effector as ee


def blank(cell):
    return isinstance(cell, float) and math.isnan(cell)


def test_before_the_first_sample_the_row_is_blank():
    assert all(blank(c) for c in ee.record_row(None, 10.0, 100))


def test_a_fresh_sample_is_written_whole():
    assert ee.record_row((5000, 31000, 40, 9.99), 10.0, 100) == [31000, 5000, 10.0, 40]


def test_a_stale_sample_is_blank_except_its_age():
    """At 100 samples/s a sample 0.5 s old means the stream stopped: the force is unknown, not 31000."""
    raw, t_ms, age, hap = ee.record_row((5000, 31000, 40, 9.5), 10.0, 100)
    assert blank(raw) and blank(t_ms) and blank(hap) and age == 500.0


@pytest.mark.parametrize("rate, limit", [(100, 0.1), (20, 0.25), (1000, 0.1)])
def test_stale_means_five_periods_and_never_under_a_tenth_of_a_second(rate, limit):
    assert ee.stale_after(rate) == pytest.approx(limit)
    assert not blank(ee.record_row((1, 2, 3, 10.0 - limit + 0.001), 10.0, rate)[0])
    assert blank(ee.record_row((1, 2, 3, 10.0 - limit - 0.001), 10.0, rate)[0])


class _Link:
    """The shared serial link, as record_columns uses it: the stream rate it was asked for, the latest sample."""
    def __init__(self, sample):
        self.rate, self.sample = None, sample

    def set_stream(self, rate):
        self.rate = rate

    def latest(self):
        return self.sample


@pytest.mark.parametrize("params", [{}, {"end_effector.fsr_rate_hz": 0}])
def test_with_the_sensor_off_the_recorder_gets_no_columns(params, monkeypatch):
    monkeypatch.setattr(ee, "link", lambda node: pytest.fail("the link is not opened when the sensor is off"))
    assert ee.record_columns(kit.FakeNode(params)) is None


def test_the_recorders_columns_use_the_nodes_rate(monkeypatch):
    """At 20 samples/s a sample 0.2 s old is fresh (stale after 0.25 s); at the default 100 it would be blank."""
    lk = _Link((5000, 31000, 40, 99.8))
    monkeypatch.setattr(ee, "link", lambda node: lk)
    monkeypatch.setattr(ee.time, "monotonic", lambda: 100.0)
    header, row = ee.record_columns(kit.FakeNode({"end_effector.fsr_rate_hz": 20}))
    assert lk.rate == 20 and header == ee.RECORD_HEADER and header is not ee.RECORD_HEADER
    assert row() == [31000, 5000, 200.0, 40]
    lk.sample = (5000, 31000, 40, 99.7)
    assert blank(row()[0])
