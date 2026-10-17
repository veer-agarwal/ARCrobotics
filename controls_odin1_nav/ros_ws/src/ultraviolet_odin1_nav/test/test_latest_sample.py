"""Tests for the latest-only sensor handoff."""

from latest_sample import LatestSample


def test_take_returns_only_the_newest_pending_sample():
    latest = LatestSample()

    latest.put("old")
    latest.put("new")

    assert latest.take() == "new"
    assert latest.take() is None
    assert latest.received_count == 2
    assert latest.replaced_count == 1


def test_consumed_samples_are_not_counted_as_replaced():
    latest = LatestSample()

    latest.put(1)
    assert latest.take() == 1
    latest.put(2)

    assert latest.take() == 2
    assert latest.replaced_count == 0
