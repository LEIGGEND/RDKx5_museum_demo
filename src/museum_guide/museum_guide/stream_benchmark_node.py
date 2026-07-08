import json
import math
import statistics
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def percentile(values: list[float], p: float) -> float:
    if not values:
        return 0.0
    if len(values) == 1:
        return values[0]
    rank = max(0, min(len(values) - 1, math.ceil((p / 100.0) * len(values)) - 1))
    return sorted(values)[rank]


@dataclass
class BenchmarkRun:
    trace_id: str
    question: str
    exhibit_id: str
    streaming_enabled: bool
    response_mode: str
    forced_response_id: str
    timeout_sec: float
    events: Dict[str, int] = field(default_factory=dict)
    completed: bool = False
    failed: bool = False
    error: Optional[str] = None

    def record(self, event: str, monotonic_ns: int) -> None:
        self.events.setdefault(event, monotonic_ns)
        if event == 'tts_playback_complete':
            self.completed = True

    def delta_ms(self, start: str, end: str) -> Optional[float]:
        if start not in self.events or end not in self.events:
            return None
        return (self.events[end] - self.events[start]) / 1_000_000.0

    def to_report(self) -> dict:
        cloud_first_event = None
        if 'first_stream_chunk' in self.events:
            cloud_first_event = 'first_stream_chunk'
        elif 'full_response_received' in self.events:
            cloud_first_event = 'full_response_received'
        publish_event = 'first_prerecorded_publish' if 'first_prerecorded_publish' in self.events else 'first_tts_publish'
        return {
            'trace_id': self.trace_id,
            'streaming_enabled': self.streaming_enabled,
            'response_mode': self.response_mode,
            'forced_response_id': self.forced_response_id,
            'cloud_first_event': cloud_first_event,
            'command_to_request_ms': self.delta_ms('command_received', 'request_started'),
            'request_to_cloud_first_ms': self.delta_ms('request_started', cloud_first_event) if cloud_first_event else None,
            'cloud_first_to_tts_publish_ms': self.delta_ms(cloud_first_event, 'first_tts_publish') if cloud_first_event else None,
            'tts_publish_to_audio_start_ms': self.delta_ms('first_tts_publish', 'audio_playback_start'),
            'publish_to_audio_start_ms': self.delta_ms(publish_event, 'audio_playback_start'),
            'command_to_audio_start_ms': self.delta_ms('command_received', 'audio_playback_start'),
        }


class MuseumGuideStreamBenchmark(Node):
    def __init__(self):
        super().__init__('museum_guide_stream_benchmark')
        self.declare_parameter('benchmark_request_topic', '/museum_guide/benchmark_request')
        self.declare_parameter('latency_trace_topic', '/museum_guide/latency_trace')
        self.declare_parameter('playback_trace_topic', '/matcha_tts/playback_trace')
        self.declare_parameter('question', '它为什么两千多年不生锈')
        self.declare_parameter('exhibit_id', 'exhibit_001')
        self.declare_parameter('repeats', 5)
        self.declare_parameter('timeout_sec', 60.0)
        self.declare_parameter('pause_between_runs_sec', 2.0)
        self.declare_parameter('streaming_enabled', True)
        self.declare_parameter('response_mode', 'dynamic_tts')
        self.declare_parameter('forced_response_id', '')

        self.benchmark_request_topic = str(self.get_parameter('benchmark_request_topic').value)
        self.latency_trace_topic = str(self.get_parameter('latency_trace_topic').value)
        self.playback_trace_topic = str(self.get_parameter('playback_trace_topic').value)
        self.question = str(self.get_parameter('question').value)
        self.exhibit_id = str(self.get_parameter('exhibit_id').value)
        self.repeats = max(1, int(self.get_parameter('repeats').value))
        self.timeout_sec = max(1.0, float(self.get_parameter('timeout_sec').value))
        self.pause_between_runs_sec = max(0.0, float(self.get_parameter('pause_between_runs_sec').value))
        self.streaming_enabled = bool(self.get_parameter('streaming_enabled').value)
        self.response_mode = str(self.get_parameter('response_mode').value).strip() or 'dynamic_tts'
        self.forced_response_id = str(self.get_parameter('forced_response_id').value).strip()
        if self.response_mode == 'prerecorded' and not self.forced_response_id:
            raise ValueError('response_mode=prerecorded requires forced_response_id')

        self.request_pub = self.create_publisher(String, self.benchmark_request_topic, 10)
        self.latency_sub = self.create_subscription(String, self.latency_trace_topic, self.on_trace, 10)
        self.playback_sub = self.create_subscription(String, self.playback_trace_topic, self.on_trace, 10)

        self._runs: dict[str, BenchmarkRun] = {}
        self._reports: list[dict] = []
        self._condition = threading.Condition()
        self._worker = threading.Thread(target=self.run_benchmark, daemon=True)
        self._worker.start()

    def on_trace(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        trace_id = str(payload.get('trace_id') or '').strip()
        event = str(payload.get('event') or '').strip()
        monotonic_ns = int(payload.get('monotonic_ns') or 0)
        if not trace_id or not event or monotonic_ns <= 0:
            return
        with self._condition:
            run = self._runs.get(trace_id)
            if run is None:
                return
            run.record(event, monotonic_ns)
            self._condition.notify_all()

    def wait_for_run(self, run: BenchmarkRun) -> None:
        deadline = time.monotonic() + run.timeout_sec
        with self._condition:
            while not run.completed and not run.failed and time.monotonic() < deadline:
                remaining = deadline - time.monotonic()
                self._condition.wait(timeout=max(0.0, remaining))
            if not run.completed:
                run.failed = True
                run.error = 'timeout waiting for tts_playback_complete'

    def publish_request(self, run: BenchmarkRun) -> None:
        payload = {
            'trace_id': run.trace_id,
            'question': run.question,
            'exhibit_id': run.exhibit_id,
            'streaming_enabled': run.streaming_enabled,
            'response_mode': run.response_mode,
            'forced_response_id': run.forced_response_id,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        self.request_pub.publish(msg)

    def run_benchmark(self) -> None:
        time.sleep(1.0)
        self.get_logger().info(
            'starting museum guide stream benchmark: repeats=%d, streaming=%s, exhibit=%s'
            % (self.repeats, self.streaming_enabled, self.exhibit_id)
        )
        for index in range(self.repeats):
            trace_id = uuid.uuid4().hex
            run = BenchmarkRun(
                trace_id=trace_id,
                question=self.question,
                exhibit_id=self.exhibit_id,
                streaming_enabled=self.streaming_enabled,
                response_mode=self.response_mode,
                forced_response_id=self.forced_response_id,
                timeout_sec=self.timeout_sec,
            )
            with self._condition:
                self._runs[trace_id] = run
            self.publish_request(run)
            self.wait_for_run(run)
            report = run.to_report()
            report['run_index'] = index + 1
            report['failed'] = run.failed
            report['error'] = run.error
            self._reports.append(report)
            self.get_logger().info(json.dumps(report, ensure_ascii=False, sort_keys=True))
            with self._condition:
                self._runs.pop(trace_id, None)
            if index + 1 < self.repeats:
                time.sleep(self.pause_between_runs_sec)
        self.log_summary()
        rclpy.shutdown()

    def log_summary(self) -> None:
        successful = [report for report in self._reports if not report['failed']]
        if not successful:
            self.get_logger().error('benchmark finished with no successful runs')
            return
        end_to_end = [report['command_to_audio_start_ms'] for report in successful if report['command_to_audio_start_ms'] is not None]
        cloud_first = [report['request_to_cloud_first_ms'] for report in successful if report['request_to_cloud_first_ms'] is not None]
        tts_start = [report['publish_to_audio_start_ms'] for report in successful if report['publish_to_audio_start_ms'] is not None]
        summary = {
            'successful_runs': len(successful),
            'total_runs': len(self._reports),
            'streaming_enabled': self.streaming_enabled,
            'response_mode': self.response_mode,
            'forced_response_id': self.forced_response_id,
            'end_to_end_ms': {
                'p50': statistics.median(end_to_end) if end_to_end else 0.0,
                'p95': percentile(end_to_end, 95.0),
                'p99': percentile(end_to_end, 99.0),
            },
            'cloud_first_ms': {
                'p50': statistics.median(cloud_first) if cloud_first else 0.0,
                'p95': percentile(cloud_first, 95.0),
                'p99': percentile(cloud_first, 99.0),
            },
            'tts_start_ms': {
                'p50': statistics.median(tts_start) if tts_start else 0.0,
                'p95': percentile(tts_start, 95.0),
                'p99': percentile(tts_start, 99.0),
            },
        }
        self.get_logger().info('benchmark summary: %s' % json.dumps(summary, ensure_ascii=False, sort_keys=True))


def main(args=None):
    rclpy.init(args=args)
    node = MuseumGuideStreamBenchmark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
