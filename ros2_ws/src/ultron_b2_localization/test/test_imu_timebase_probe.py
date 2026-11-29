import importlib.util
from pathlib import Path

_PROBE_PATH = Path(__file__).parents[1] / "tools" / "imu_timebase_probe.py"
_SPEC = importlib.util.spec_from_file_location("imu_timebase_probe", _PROBE_PATH)
_PROBE = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_PROBE)


def test_summary_computes_receipt_gaps_per_topic():
    clock = [{"steady_ns": 1_000_000_000, "source_clock_ns": 10_000_000_000, "local_ros_ns": 10_000_000_000}]
    samples = [
        {
            "topic": "imu",
            "steady_ns": 1_001_000_000,
            "header_ns": 10_000_000_000,
            "local_ros_ns": 10_000_000_000,
        },
        {
            "topic": "imu",
            "steady_ns": 1_011_000_000,
            "header_ns": 10_010_000_000,
            "local_ros_ns": 10_010_000_000,
        },
    ]

    summary = _PROBE._summary(samples, clock)

    assert summary["topics"]["imu"]["count"] == 2
    assert summary["topics"]["imu"]["receipt_gap_ms"]["median"] == 10.0


def test_sensor_stamp_pairing_separates_header_offset_from_receipt_interval():
    samples = [
        {"topic": "points_raw", "header_ns": 1_000_000_000, "steady_ns": 5_000_000_000},
        {"topic": "points_filtered", "header_ns": 1_000_000_000, "steady_ns": 5_050_000_000},
        {"topic": "mola_odom_raw", "header_ns": 1_050_000_000, "steady_ns": 5_100_000_000},
    ]

    raw_to_filtered = _PROBE._nearest_stamp_correlation(samples, "points_raw", "points_filtered")
    filtered_to_odom = _PROBE._nearest_stamp_correlation(samples, "points_filtered", "mola_odom_raw")

    assert raw_to_filtered["sensor_stamp_delta_ms"]["median"] == 0.0
    assert raw_to_filtered["steady_receipt_delta_ms"]["median"] == 50.0
    assert filtered_to_odom["sensor_stamp_delta_ms"]["median"] == 50.0
    assert filtered_to_odom["steady_receipt_delta_ms"]["median"] == 50.0


def test_pose_motion_summary_persists_only_aggregate_movement():
    result = _PROBE._pose_motion_summary(
        {
            "ground_truth": [
                {"header_ns": 1_000_000_000, "x": 0.0, "y": 0.0, "yaw": 0.0},
                {"header_ns": 2_000_000_000, "x": 0.3, "y": 0.4, "yaw": 0.0},
            ],
        }
    )

    assert result["ground_truth"]["net_displacement_m"] == 0.5
    assert result["ground_truth"]["path_length_m"] == 0.5
    assert result["ground_truth"]["moving_intervals"] == 1
    assert "x" not in result["ground_truth"] and "y" not in result["ground_truth"]
