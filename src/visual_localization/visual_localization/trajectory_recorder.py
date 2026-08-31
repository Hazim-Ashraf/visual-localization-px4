"""Record time-matched SLAM and Gazebo poses only after SLAM initialization."""
import csv
from collections import deque
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray

from .results_dir import project_results_dir

def stamp_ns(m): return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
def fields(m):
    p, q = m.pose.position, m.pose.orientation
    return (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

class TrajectoryRecorder(Node):
    def __init__(self):
        super().__init__('trajectory_recorder')
        for name, value in [('orb_pose_topic', '/orb_slam3/pose'), ('ground_truth_topic', '/model/x500_stereo/pose'), ('initialization_topic', '/orb_slam3/initialized'), ('stats_topic', '/orb_slam3/stats'), ('csv_path', ''), ('max_pair_age_sec', 0.05)]: self.declare_parameter(name, value)
        self.initialized, self.last = False, -1
        self.max_age = int(float(self.get_parameter('max_pair_age_sec').value) * 1e9)
        self.orb, self.truth = deque(maxlen=200), deque(maxlen=200)
        # Stats (feature/timing) arrive on their own topic at camera rate, independent of
        # whether tracking is currently OK; a recorded row just carries whatever the most
        # recent values were, same best-effort spirit as the pose matching below.
        self.latest_stats = (float('nan'), float('nan'), float('nan'))
        # match() can silently drop a sample for three different reasons (not initialized
        # yet, no ground-truth candidate within max_pair_age_sec, or an out-of-order/
        # duplicate stamp) -- a long run has been observed to go from "recording fine" to
        # "recording literally nothing" for minutes at a stretch with no other symptom:
        # /orb_slam3/initialized still flips true, stereo_node keeps logging Tracking
        # state=OK, but every match() call keeps hitting one of these three returns. Log a
        # periodic summary so a stall like that is visible live instead of only being
        # discoverable afterwards by diffing CSV row count against flight duration.
        self.written = 0
        self.skipped_not_ready = 0
        self.skipped_age = 0
        self.skipped_duplicate = 0
        self.create_timer(10.0, self.report_stats)
        # Fixed filename, not a per-run timestamp: each new recording overwrites the
        # last rather than piling up files, matching offline_evaluator's fixed output
        # names -- pass csv_path explicitly to keep a run around under its own name.
        configured_path = self.get_parameter('csv_path').value
        path = Path(configured_path).expanduser() if configured_path else project_results_dir() / 'trajectory_input.csv'
        path.parent.mkdir(parents=True, exist_ok=True)
        self.file = path.open('w', newline='', encoding='utf-8'); self.writer = csv.writer(self.file)
        self.writer.writerow(['stamp_sec', 'orb_x', 'orb_y', 'orb_z', 'orb_qx', 'orb_qy', 'orb_qz', 'orb_qw', 'gt_x', 'gt_y', 'gt_z', 'gt_qx', 'gt_qy', 'gt_qz', 'gt_qw', 'keypoint_count', 'mapped_count', 'track_time_ms'])
        self.create_subscription(Bool, self.get_parameter('initialization_topic').value, self.init_cb, 10)
        self.create_subscription(PoseStamped, self.get_parameter('orb_pose_topic').value, self.orb_cb, 50)
        self.create_subscription(PoseStamped, self.get_parameter('ground_truth_topic').value, self.truth_cb, 50)
        self.create_subscription(Float64MultiArray, self.get_parameter('stats_topic').value, self.stats_cb, 50)
        self.get_logger().info('Input CSV: ' + str(path))
        self.get_logger().info('Waiting for True on ' + self.get_parameter('initialization_topic').value)
    def init_cb(self, m):
        # /orb_slam3/initialized republishes every frame (~30 Hz) once tracking is OK,
        # not just on a change -- log only on an actual transition, or this floods the
        # console with an identical line dozens of times per second.
        if m.data != self.initialized:
            self.get_logger().info('Recording started' if m.data else 'Recording paused: SLAM not initialized')
        self.initialized = m.data
    def orb_cb(self, m): self.orb.append(m); self.match(m, self.truth, False)
    def truth_cb(self, m): self.truth.append(m); self.match(m, self.orb, True)
    def stats_cb(self, m):
        if len(m.data) >= 3: self.latest_stats = tuple(m.data[:3])
    def match(self, ref, other, ref_is_truth):
        if not self.initialized or not other:
            self.skipped_not_ready += 1
            return
        rs = stamp_ns(ref); candidate = min(other, key=lambda item: abs(stamp_ns(item)-rs)); cs = stamp_ns(candidate)
        if rs and cs and abs(rs-cs) > self.max_age:
            self.skipped_age += 1
            return
        orb, truth = (candidate, ref) if ref_is_truth else (ref, candidate)
        output_stamp = stamp_ns(orb) or stamp_ns(truth)
        if output_stamp <= self.last:
            self.skipped_duplicate += 1
            return
        self.writer.writerow([output_stamp / 1e9, *fields(orb), *fields(truth), *self.latest_stats]); self.file.flush(); self.last = output_stamp
        self.written += 1
    def report_stats(self):
        self.get_logger().info(
            'Recorder stats: written=%d skipped(not_ready=%d, age=%d, duplicate=%d) '
            'orb_buf=%d truth_buf=%d last_stamp=%.3f' % (
                self.written, self.skipped_not_ready, self.skipped_age, self.skipped_duplicate,
                len(self.orb), len(self.truth), self.last / 1e9 if self.last > 0 else -1.0))
    def destroy_node(self): self.file.close(); return super().destroy_node()

def main(args=None):
    rclpy.init(args=args); node = TrajectoryRecorder()
    try: rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        try: node.destroy_node()
        except KeyboardInterrupt: pass
        if rclpy.ok(): rclpy.shutdown()
