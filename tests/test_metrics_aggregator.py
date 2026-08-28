"""
Unit tests for DataCollector and MetricsAggregator — the KPI pipeline.
Pure Python; no simulator required.
"""
from __future__ import annotations
import pytest
from src.analytics.data_collector import DataCollector
from src.analytics.metrics_aggregator import MetricsAggregator
from src.analytics.scenario_metrics import ScenarioMetrics
from src.protocol import (
    ReservationGrant, ReservationDeny, ReservationCancel, DenyReason,
)
from src.state.tile_time_pair import TileTimePair


@pytest.fixture
def collector():
    return DataCollector()


@pytest.fixture
def aggregator():
    return MetricsAggregator()


def grant(vehicle_id="v1", request_id="r1"):
    return ReservationGrant(
        vehicle_id=vehicle_id, request_id=request_id,
        confirmed_arrival_time=10.0, speed_profile=[8.0],
        reserved_tiles=[TileTimePair(1, 200)], intersection_id="INT_01",
    )


def deny(vehicle_id="v1", request_id="r1"):
    return ReservationDeny(
        vehicle_id=vehicle_id, request_id=request_id,
        reason=DenyReason.CONFLICT, earliest_retry_time=11.0,
        intersection_id="INT_01",
    )


class TestWaitTimeMeasurement:
    def test_wait_spans_the_whole_negotiation(self, collector):
        """
        A request and its response resolve within one tick, so measuring from
        the latest request would report zero for every vehicle. The wait that
        matters runs from the vehicle's first attempt to the grant it acts on.
        """
        collector.notify_request("v1", sim_time=10.0)
        collector.notify_deny(deny(), sim_time=10.0)
        collector.notify_request("v1", sim_time=13.0)   # retry
        collector.notify_grant(grant(request_id="r2"), sim_time=13.0)
        assert collector.grants[0].wait_time == pytest.approx(3.0)

    def test_immediate_grant_records_no_wait(self, collector):
        collector.notify_request("v1", sim_time=10.0)
        collector.notify_grant(grant(), sim_time=10.0)
        assert collector.grants[0].wait_time == 0.0

    def test_a_later_approach_starts_a_fresh_wait(self, collector):
        """Clearing one intersection must not carry its wait into the next."""
        collector.notify_request("v1", sim_time=10.0)
        collector.notify_grant(grant(request_id="r1"), sim_time=12.0)
        collector.notify_request("v1", sim_time=30.0)
        collector.notify_grant(grant(request_id="r2"), sim_time=31.0)
        assert collector.grants[1].wait_time == pytest.approx(1.0)

    def test_vehicles_are_tracked_independently(self, collector):
        collector.notify_request("v1", sim_time=10.0)
        collector.notify_request("v2", sim_time=20.0)
        collector.notify_grant(grant(vehicle_id="v2", request_id="r2"), sim_time=25.0)
        assert collector.grants[0].wait_time == pytest.approx(5.0)

    def test_grant_without_a_recorded_request_reports_no_wait(self, collector):
        collector.notify_grant(grant(), sim_time=10.0)
        assert collector.grants[0].wait_time == 0.0


class TestCollectorRecording:
    def test_records_denials_with_their_reason(self, collector):
        collector.notify_deny(deny(), sim_time=10.0)
        assert collector.denials[0].reason == "CONFLICT"

    def test_records_cancellations(self, collector):
        collector.notify_cancel(ReservationCancel("v1", "r1", reason="late"))
        assert len(collector.cancellations) == 1

    def test_a_persisting_crash_is_not_a_running_total(self, collector):
        """
        The simulator reports how many vehicles are colliding *now*, not how
        many collisions have happened. Summing it counted one crash once per
        step it persisted, so a single collision lasting half a second was
        reported as ten.
        """
        collector.notify_collisions(2)
        collector.notify_collisions(2)
        collector.notify_collisions(2)
        assert collector.collisions == 1

    def test_a_crash_that_grows_is_still_one_crash(self, collector):
        """The gauge counts vehicles; the metric counts collisions."""
        collector.notify_collisions(1)
        collector.notify_collisions(3)
        collector.notify_collisions(0)
        assert collector.collisions == 1

    def test_a_clean_run_reports_none(self, collector):
        for _ in range(100):
            collector.notify_collisions(0)
        assert collector.collisions == 0

    def test_reset_clears_everything(self, collector):
        collector.notify_request("v1", 10.0)
        collector.notify_grant(grant(), 10.0)
        collector.notify_deny(deny(), 10.0)
        collector.notify_collisions(1)
        collector.notify_throughput("INT_01", 10.0, 5.0)
        collector.reset()
        assert not collector.grants
        assert not collector.denials
        assert not collector.throughput_snapshots
        assert collector.collisions == 0

    def test_reset_clears_pending_wait_measurements(self, collector):
        """A wait left open across a reset would be measured against a new run."""
        collector.notify_request("v1", sim_time=10.0)
        collector.reset()
        collector.notify_grant(grant(), sim_time=100.0)
        assert collector.grants[0].wait_time == 0.0


class TestAggregation:
    def test_empty_collector_produces_zeroed_metrics(self, collector, aggregator):
        m = aggregator.aggregate(collector, "Light", "FIFO")
        assert isinstance(m, ScenarioMetrics)
        assert m.total_grants == 0
        assert m.denial_rate == 0.0
        assert m.mean_wait_time == 0.0

    def test_counts_and_labels_are_carried_through(self, collector, aggregator):
        collector.notify_grant(grant(), 10.0)
        collector.notify_deny(deny(), 10.0)
        m = aggregator.aggregate(collector, "Heavy", "FIFO")
        assert (m.scenario_name, m.policy_name) == ("Heavy", "FIFO")
        assert (m.total_grants, m.total_denials) == (1, 1)

    def test_denial_rate_is_denials_over_all_decisions(self, collector, aggregator):
        for i in range(3):
            collector.notify_grant(grant(request_id=f"g{i}"), 10.0)
        collector.notify_deny(deny(), 10.0)
        assert aggregator.aggregate(collector, "s", "p").denial_rate == pytest.approx(0.25)

    def test_mean_wait_time_averages_the_grants(self, collector, aggregator):
        collector.notify_request("v1", 0.0)
        collector.notify_grant(grant(vehicle_id="v1", request_id="r1"), 2.0)
        collector.notify_request("v2", 0.0)
        collector.notify_grant(grant(vehicle_id="v2", request_id="r2"), 4.0)
        assert aggregator.aggregate(collector, "s", "p").mean_wait_time == pytest.approx(3.0)

    def test_p95_reflects_the_tail(self, collector, aggregator):
        """94 quick vehicles and 6 slow ones: the tail is inside the top 5%."""
        for i in range(94):
            collector.notify_request(f"v{i}", 0.0)
            collector.notify_grant(grant(vehicle_id=f"v{i}", request_id=f"r{i}"), 1.0)
        for i in range(6):
            collector.notify_request(f"vx{i}", 0.0)
            collector.notify_grant(grant(vehicle_id=f"vx{i}", request_id=f"rx{i}"), 100.0)
        m = aggregator.aggregate(collector, "s", "p")
        assert m.p95_wait_time > m.mean_wait_time

    def test_p95_is_not_the_maximum(self, collector, aggregator):
        """
        Regression: a truncating rank returned the largest sample whenever
        n * 95/100 was a whole number, so a single outlier among 20 vehicles
        was reported as the 95th percentile.
        """
        for i in range(19):
            collector.notify_request(f"v{i}", 0.0)
            collector.notify_grant(grant(vehicle_id=f"v{i}", request_id=f"r{i}"), 1.0)
        collector.notify_request("vx", 0.0)
        collector.notify_grant(grant(vehicle_id="vx", request_id="rx"), 100.0)
        m = aggregator.aggregate(collector, "s", "p")
        assert m.p95_wait_time == 1.0

    def test_throughput_is_averaged_over_snapshots(self, collector, aggregator):
        collector.notify_throughput("INT_01", 10.0, 4.0)
        collector.notify_throughput("INT_01", 20.0, 6.0)
        assert aggregator.aggregate(collector, "s", "p").mean_throughput_vpm == pytest.approx(5.0)

    def test_collisions_reach_the_metrics(self, collector, aggregator):
        collector.notify_collisions(2)
        assert aggregator.aggregate(collector, "s", "p").total_collisions == 1

    def test_summary_string_reports_the_headline_kpis(self, collector, aggregator):
        collector.notify_grant(grant(), 10.0)
        text = str(aggregator.aggregate(collector, "Light", "FIFO"))
        assert "Light" in text and "Collisions" in text
