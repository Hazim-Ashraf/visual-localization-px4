#!/usr/bin/env python3
"""Offline trajectory evaluation and visualization; a plain Python script with no
ROS dependency at runtime (only stdlib + matplotlib, which itself requires numpy --
used here for the alignment fit), so it also runs directly as `python3
offline_evaluator.py` -- not just via `ros2 run visual_localization
offline_evaluator`. It reads a trajectory_recorder CSV (poses + per-frame ORB-SLAM3
feature/timing stats), aligns ORB-SLAM3's arbitrary map frame to Gazebo's world frame
with a best-fit rotation+translation over the WHOLE trajectory (Kabsch/Umeyama --
the same method TUM RGB-D's evaluate_ate.py and evo's `traj --align` use), and
reports:
  - position error / attitude error (mean, RMSE, max) -- accuracy
  - roll/pitch/yaw error (mean, RMSE, max of each, signed per-sample) -- which
    axis any orientation error is actually on, rather than just one combined angle
  - keypoint_count, mapped_count per frame -- how much the tracker had to work with
  - track_time_ms per frame -- per-frame TrackStereo() wall-clock cost
  - duration_sec/duration_formatted -- how long the recording ran, plus
    recording_completed_at/evaluated_at real-world timestamps (ISO 8601)
It writes a scored CSV and a JSON summary next to the input, and four PNGs into
a plots/ subfolder: 2D top-down trajectory, 3D trajectory (each showing ground
truth, the rotation-aligned SLAM estimate, and the raw un-rotated SLAM estimate,
so a genuine SLAM tracking failure -- the raw trajectory's shape itself curving
away from ground truth -- can be told apart from a harmless arbitrary initial
map-frame offset), a 2x2 error-over-time grid (position, roll, pitch, yaw), and
feature count/`TrackStereo` time over time. Every output uses a fixed name, so
re-running overwrites the previous evaluation rather than piling up files.
"""
import argparse
import csv
import json
from datetime import datetime, timezone
from math import degrees, isnan, sqrt
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 -- registers the '3d' projection

try:
    from .pose_math import angular_error_rad, compose, euler_from_quaternion, position_error
    from .results_dir import project_results_dir
except ImportError:
    # Running as a plain script (no package context): pose_math.py and
    # results_dir.py sit right next to this file, so a path-relative import
    # works without installing or building anything.
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from pose_math import angular_error_rad, compose, euler_from_quaternion, position_error
    from results_dir import project_results_dir


def transform(row, key):
    return (
        (float(row[key + '_x']), float(row[key + '_y']), float(row[key + '_z'])),
        (float(row[key + '_qx']), float(row[key + '_qy']), float(row[key + '_qz']), float(row[key + '_qw'])),
    )


def stat_or_none(value):
    """CSV rows recorded before a stats topic ever fired carry 'nan'; keep those
    samples for pose accuracy but exclude them from feature/timing statistics
    rather than polluting a mean with NaN."""
    try:
        x = float(value)
        return None if isnan(x) else x
    except (KeyError, TypeError, ValueError):
        return None


def kabsch_align(source_positions, target_positions):
    """Best-fit rotation + translation (no scale -- stereo already has real metric
    scale) minimizing squared position error over ALL samples. Aligning off a
    single sample's orientation instead (as an earlier version of this evaluator
    did) is fragile: a few degrees of error in just that one reading, applied
    across meters of trajectory, dwarfs any real tracking error and can make an
    accurate run look catastrophically bad."""
    source = np.asarray(source_positions)
    target = np.asarray(target_positions)
    src_mean = source.mean(axis=0)
    tgt_mean = target.mean(axis=0)
    u, _, vt = np.linalg.svd((source - src_mean).T @ (target - tgt_mean))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    t = tgt_mean - r @ src_mean
    return r, tuple(t)


def quaternion_from_matrix(m):
    """3x3 rotation matrix (row-major, m[i][j]) -> xyzw quaternion."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = sqrt(tr + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)


def wrap_deg(angle):
    """Wrap to (-180, 180] -- a roll/pitch/yaw error near the +-180 boundary
    should read as small, not as ~360."""
    return (angle + 180.0) % 360.0 - 180.0


def split_into_segments(rows, gap_threshold_sec=1.0):
    """Split into runs of samples with no timestamp gap bigger than
    gap_threshold_sec. A long recording can span several tracking-loss/recovery
    cycles; each recovery is ORB-SLAM3 reinitializing (a fresh Atlas map with its
    own arbitrary origin/orientation, unrelated to the previous one), so a single
    rigid transform can't align the whole file at once -- it needs its own
    alignment per continuous segment, or the fit becomes a meaningless compromise
    across physically unrelated map frames (confirmed empirically: attempting a
    single whole-file alignment on a multi-segment recording gave a 7m position
    RMSE and 130+ degree attitude error even though each segment individually
    tracked well)."""
    segments, current = [], [rows[0]]
    for prev, row in zip(rows, rows[1:]):
        if float(row['stamp_sec']) - float(prev['stamp_sec']) > gap_threshold_sec:
            segments.append(current)
            current = []
        current.append(row)
    segments.append(current)
    return segments


def summarize(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {
        'mean': sum(values) / len(values),
        'max': max(values),
        'min': min(values),
    }


def evaluate(source, output=None, min_segment_samples=10):
    """min_segment_samples: a continuous tracking segment (see split_into_segments)
    needs more than a handful of samples for Kabsch to have enough spatial spread
    to pin down a rotation reliably -- a 5-sample segment spanning 0.14s of
    near-stationary motion is nearly degenerate (any rotation about the short,
    nearly-collinear path fits about equally well), and one bad fit like that can
    dominate the aggregate max/RMSE despite contributing a tiny fraction of total
    samples. 10 is a practical floor for real recordings, not a precisely derived
    one; tests pass a smaller value to keep their fixtures small."""
    with source.open(newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        raise ValueError('Need at least two synchronized post-initialization samples')

    segments = [seg for seg in split_into_segments(rows) if len(seg) >= min_segment_samples]
    dropped = len(rows) - sum(len(seg) for seg in segments)

    samples = []
    for segment_index, seg in enumerate(segments):
        orb_positions = [transform(row, 'orb')[0] for row in seg]
        gt_positions = [transform(row, 'gt')[0] for row in seg]
        align_r, align_t = kabsch_align(orb_positions, gt_positions)
        align = (align_t, quaternion_from_matrix(align_r))
        # Translation-only offset (no rotation correction), anchored to this segment's
        # own first sample: shifts ORB-SLAM3's raw map-frame trajectory to start at the
        # same point as ground truth, without hiding orientation error the way the full
        # `align` transform above does. Plotting this next to the rotation-aligned
        # estimate shows whether the SLAM estimate itself curves away from ground
        # truth's shape (a real tracking failure) as opposed to just starting off in an
        # arbitrarily rotated map frame (expected and harmless).
        raw_offset = tuple(transform(seg[0], 'gt')[0][i] - transform(seg[0], 'orb')[0][i] for i in range(3))
        for row in seg:
            orb = transform(row, 'orb')
            estimate = compose(align, orb)
            raw = ((orb[0][0] + raw_offset[0], orb[0][1] + raw_offset[1], orb[0][2] + raw_offset[2]), orb[1])
            truth = transform(row, 'gt')
            pos = position_error(estimate[0], truth[0])
            angle = degrees(angular_error_rad(estimate[1], truth[1]))
            est_roll, est_pitch, est_yaw = euler_from_quaternion(estimate[1])
            gt_roll, gt_pitch, gt_yaw = euler_from_quaternion(truth[1])
            roll_err = wrap_deg(degrees(est_roll - gt_roll))
            pitch_err = wrap_deg(degrees(est_pitch - gt_pitch))
            yaw_err = wrap_deg(degrees(est_yaw - gt_yaw))
            keypoints = stat_or_none(row.get('keypoint_count'))
            mapped = stat_or_none(row.get('mapped_count'))
            track_ms = stat_or_none(row.get('track_time_ms'))
            samples.append((float(row['stamp_sec']), estimate, truth, pos, angle, keypoints, mapped, track_ms, raw,
                             roll_err, pitch_err, yaw_err, segment_index))
    if not samples:
        raise ValueError('No continuous tracking segment had at least %d synchronized samples '
                          '(a segment is a run of samples with no timestamp gap over 1s)' % min_segment_samples)

    pos = [s[3] for s in samples]
    angle = [s[4] for s in samples]
    keypoints = [s[5] for s in samples]
    mapped = [s[6] for s in samples]
    track_ms = [s[7] for s in samples]
    roll_err = [s[9] for s in samples]
    pitch_err = [s[10] for s in samples]
    yaw_err = [s[11] for s in samples]

    def error_summary(values):
        magnitudes = [abs(v) for v in values]
        return {
            'rmse_deg': sqrt(sum(x * x for x in values) / len(values)),
            'mean_deg': sum(magnitudes) / len(magnitudes),
            'max_deg': max(magnitudes),
        }

    duration_sec = samples[-1][0] - samples[0][0]
    minutes, seconds = divmod(duration_sec, 60)
    # The CSV only carries simulation-clock stamps (stamp_sec), not a real calendar
    # time, and trajectory_recorder writes a fixed filename that no longer has a
    # timestamp of its own (see "Evaluate the run" in the README) -- the input
    # file's own last-modified time (roughly when the last row was written, i.e.
    # end of recording) is the only real-world time anchor available without
    # changing the recorder, so that's what's reported here.
    recording_completed_at = datetime.fromtimestamp(source.stat().st_mtime).astimezone().isoformat()
    evaluated_at = datetime.now(timezone.utc).astimezone().isoformat()

    summary = {
        'samples': len(samples),
        'segments': len(segments),
        'dropped_short_segment_samples': dropped,
        'duration_sec': duration_sec,
        'duration_formatted': '%dm %.1fs' % (minutes, seconds),
        'recording_completed_at': recording_completed_at,
        'evaluated_at': evaluated_at,
        'position_rmse_m': sqrt(sum(x * x for x in pos) / len(pos)),
        'position_mean_m': sum(pos) / len(pos),
        'position_max_m': max(pos),
        'attitude_rmse_deg': sqrt(sum(x * x for x in angle) / len(angle)),
        'attitude_mean_deg': sum(angle) / len(angle),
        'attitude_max_deg': max(angle),
        'roll_error': error_summary(roll_err),
        'pitch_error': error_summary(pitch_err),
        'yaw_error': error_summary(yaw_err),
        'keypoint_count': summarize(keypoints),
        'mapped_count': summarize(mapped),
        'track_time_ms': summarize(track_ms),
    }

    stem = source.stem.removesuffix('_input')
    output = output or source.parent
    output.mkdir(parents=True, exist_ok=True)
    (output / (stem + '_summary.json')).write_text(json.dumps(summary, indent=2), encoding='utf-8')

    with (output / (stem + '_output.csv')).open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['stamp_sec', 'segment', 'estimated_x', 'estimated_y', 'estimated_z',
                    'ground_truth_x', 'ground_truth_y', 'ground_truth_z',
                    'raw_x', 'raw_y', 'raw_z',
                    'position_error_m', 'attitude_error_deg',
                    'roll_error_deg', 'pitch_error_deg', 'yaw_error_deg',
                    'keypoint_count', 'mapped_count', 'track_time_ms'])
        for t, e, g, p, a, kp, mp, tm, raw, re, pe, ye, seg in samples:
            w.writerow([t, seg, *e[0], *g[0], *raw[0], p, a, re, pe, ye, kp, mp, tm])

    # Break each plotted line at segment boundaries (a NaN row) instead of drawing a
    # straight connector across a tracking-loss gap between two unrelated map frames.
    nan = float('nan')

    def series(getter):
        values = []
        for i, s in enumerate(samples):
            if i > 0 and s[12] != samples[i - 1][12]:
                values.append(nan)
            values.append(getter(s))
        return values

    time = series(lambda s: s[0] - samples[0][0])
    gt_x = series(lambda s: s[2][0][0])
    gt_y = series(lambda s: s[2][0][1])
    gt_z = series(lambda s: s[2][0][2])
    est_x = series(lambda s: s[1][0][0])
    est_y = series(lambda s: s[1][0][1])
    est_z = series(lambda s: s[1][0][2])
    raw_x = series(lambda s: s[8][0][0])
    raw_y = series(lambda s: s[8][0][1])
    raw_z = series(lambda s: s[8][0][2])
    pos = series(lambda s: s[3])
    roll_err = series(lambda s: s[9])
    pitch_err = series(lambda s: s[10])
    yaw_err = series(lambda s: s[11])
    keypoints = series(lambda s: s[5])
    mapped = series(lambda s: s[6])
    track_ms = series(lambda s: s[7])

    plots_dir = output / 'plots'
    plots_dir.mkdir(parents=True, exist_ok=True)

    def save(fig, name):
        fig.tight_layout()
        fig.savefig(plots_dir / name, dpi=160)
        plt.close(fig)

    fig_2d, ax_2d = plt.subplots(figsize=(7, 6))
    ax_2d.plot(gt_x, gt_y, label='Gazebo ground truth')
    ax_2d.plot(est_x, est_y, '--', label='ORB-SLAM3 aligned')
    ax_2d.plot(raw_x, raw_y, ':', label='ORB-SLAM3 raw', alpha=0.7)
    ax_2d.set(title='Top-down trajectory (X-Y)', xlabel='X [m]', ylabel='Y [m]')
    ax_2d.axis('equal')
    ax_2d.legend()
    ax_2d.grid()
    save(fig_2d, 'trajectory_2d.png')

    fig_3d = plt.figure(figsize=(7, 6))
    ax_3d = fig_3d.add_subplot(projection='3d')
    ax_3d.plot(gt_x, gt_y, gt_z, label='Gazebo ground truth')
    ax_3d.plot(est_x, est_y, est_z, '--', label='ORB-SLAM3 aligned')
    ax_3d.plot(raw_x, raw_y, raw_z, ':', label='ORB-SLAM3 raw', alpha=0.7)
    ax_3d.set(title='3D trajectory', xlabel='X [m]', ylabel='Y [m]', zlabel='Z [m]')
    ax_3d.legend()
    save(fig_3d, 'trajectory_3d.png')

    fig_err, ((ax_pos_err, ax_roll_err), (ax_pitch_err, ax_yaw_err)) = plt.subplots(
        2, 2, figsize=(11, 8), sharex=True)
    ax_pos_err.plot(time, pos, color='tab:blue')
    ax_pos_err.set(title='Position error over time', ylabel='Position error [m]')
    ax_pos_err.grid()
    ax_roll_err.plot(time, roll_err, color='tab:red')
    ax_roll_err.axhline(0, color='black', linewidth=0.6)
    ax_roll_err.set(title='Roll error over time', ylabel='Roll error [deg]')
    ax_roll_err.grid()
    ax_pitch_err.plot(time, pitch_err, color='tab:green')
    ax_pitch_err.axhline(0, color='black', linewidth=0.6)
    ax_pitch_err.set(title='Pitch error over time', xlabel='Time after initialization [s]',
                      ylabel='Pitch error [deg]')
    ax_pitch_err.grid()
    ax_yaw_err.plot(time, yaw_err, color='tab:orange')
    ax_yaw_err.axhline(0, color='black', linewidth=0.6)
    ax_yaw_err.set(title='Yaw error over time', xlabel='Time after initialization [s]', ylabel='Yaw error [deg]')
    ax_yaw_err.grid()
    save(fig_err, 'error.png')

    fig_perf, ax_perf = plt.subplots(figsize=(9, 6))
    ax_perf.plot(time, keypoints, label='Keypoints/frame', alpha=0.7)
    ax_perf.plot(time, mapped, label='Mapped points/frame', alpha=0.7)
    ax_perf.set(title='Feature count and running time', xlabel='Time after initialization [s]', ylabel='Count')
    ax_perf.legend(loc='upper left')
    ax_perf2 = ax_perf.twinx()
    ax_perf2.plot(time, track_ms, color='tab:red', alpha=0.5, label='TrackStereo [ms]')
    ax_perf2.set_ylabel('TrackStereo time [ms]')
    ax_perf2.legend(loc='upper right')
    save(fig_perf, 'performance.png')

    return summary


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input', type=Path, help="Defaults to the project's results/trajectory_input.csv")
    p.add_argument('--output-dir', type=Path, help='Defaults to the input CSV directory')
    a = p.parse_args(argv)
    source = a.input.expanduser() if a.input else project_results_dir() / 'trajectory_input.csv'
    print(json.dumps(evaluate(source, a.output_dir.expanduser() if a.output_dir else None), indent=2))


if __name__ == '__main__':
    main()
