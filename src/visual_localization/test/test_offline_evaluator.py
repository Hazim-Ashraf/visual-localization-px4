import csv

from visual_localization.offline_evaluator import evaluate


HEADER = ['stamp_sec', 'orb_x', 'orb_y', 'orb_z', 'orb_qx', 'orb_qy', 'orb_qz', 'orb_qw', 'gt_x', 'gt_y', 'gt_z', 'gt_qx', 'gt_qy', 'gt_qz', 'gt_qw']


def test_offline_evaluation_writes_results(tmp_path):
    source = tmp_path / 'run.csv'
    with source.open('w', newline='') as file:
        writer = csv.writer(file); writer.writerow(HEADER)
        writer.writerow([0, 0, 0, 0, 0, 0, 0, 1, 10, 5, 0, 0, 0, 0, 1])
        writer.writerow([1, 1, 0, 0, 0, 0, 0, 1, 11.2, 5, 0, 0, 0, 0, 1])
    result = evaluate(source, tmp_path / 'result', min_segment_samples=2)
    assert result['samples'] == 2
    # Kabsch/Umeyama alignment minimizes SUM of squared error across all samples, so
    # with only 2 collinear points and a 0.2m separation mismatch (orb: 0->1, gt:
    # 10->11.2), it splits the residual evenly (0.1m each) rather than forcing sample
    # 0 to align exactly the way a first-sample-only alignment would.
    assert abs(result['position_rmse_m'] - 0.1) < 1e-9
    for name in ['trajectory_2d.png', 'trajectory_3d.png', 'error.png', 'performance.png']:
        assert (tmp_path / 'result' / 'plots' / name).exists()
    with (tmp_path / 'result' / 'run_output.csv').open(newline='') as file:
        output_rows = list(csv.DictReader(file))
    # raw_* is the translation-only (no rotation correction) ORB-SLAM3 estimate: the first
    # sample always lands exactly on ground truth by construction (10, 5), and the second
    # sample carries forward orb's own (1, 0) delta on top of that offset -- (11, 5).
    assert float(output_rows[0]['raw_x']) == 10.0
    assert float(output_rows[1]['raw_x']) == 11.0
    # No stats topic ever fired in this recording (old-style CSV) -- feature/timing
    # summaries must degrade to None rather than crash on missing/NaN columns.
    assert result['keypoint_count'] is None
    assert result['track_time_ms'] is None


def test_offline_evaluation_aligns_each_tracking_segment_independently(tmp_path):
    """A tracking-loss/recovery cycle mid-recording means ORB-SLAM3 reinitialized:
    a fresh map with its own arbitrary orientation, unrelated to the one before the
    gap. A single whole-file alignment can't reconcile two segments related by
    different rotations -- segment-aware alignment (one Kabsch fit per continuous
    run) should recover near-zero error for both anyway."""
    source = tmp_path / 'run.csv'
    with source.open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(HEADER)
        # Segment 1 (t=0..9s): orb and ground truth agree exactly -- identity.
        for i in range(10):
            writer.writerow([i, i, 0, 0, 0, 0, 0, 1, i, 0, 0, 0, 0, 0, 1])
        # A >1s gap here is a fresh tracking segment, per split_into_segments.
        # Segment 2 (t=11..20s): same orb readings, but ground truth is rotated 90
        # degrees relative to segment 1's map frame -- a different reinitialized map.
        for i in range(10):
            writer.writerow([11 + i, i, 0, 0, 0, 0, 0, 1, 0, i, 0, 0, 0, 0, 1])
    result = evaluate(source, tmp_path / 'result')
    assert result['segments'] == 2
    assert result['samples'] == 20
    assert result['position_rmse_m'] < 1e-6


STATS_HEADER = HEADER + ['keypoint_count', 'mapped_count', 'track_time_ms']


def test_offline_evaluation_summarizes_feature_and_timing_stats(tmp_path):
    source = tmp_path / 'run.csv'
    with source.open('w', newline='') as file:
        writer = csv.writer(file); writer.writerow(STATS_HEADER)
        writer.writerow([0, 0, 0, 0, 0, 0, 0, 1, 10, 5, 0, 0, 0, 0, 1, 500, 300, 12.5])
        writer.writerow([1, 1, 0, 0, 0, 0, 0, 1, 11.2, 5, 0, 0, 0, 0, 1, 600, 400, 17.5])
        writer.writerow([2, 2, 0, 0, 0, 0, 0, 1, 12.2, 5, 0, 0, 0, 0, 1, 'nan', 'nan', 'nan'])
    result = evaluate(source, tmp_path / 'result', min_segment_samples=2)
    assert result['samples'] == 3
    assert result['keypoint_count'] == {'mean': 550.0, 'max': 600.0, 'min': 500.0}
    assert result['mapped_count'] == {'mean': 350.0, 'max': 400.0, 'min': 300.0}
    assert result['track_time_ms'] == {'mean': 15.0, 'max': 17.5, 'min': 12.5}
    for name in ['trajectory_2d.png', 'trajectory_3d.png', 'error.png', 'performance.png']:
        assert (tmp_path / 'result' / 'plots' / name).exists()
